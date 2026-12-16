#!/usr/bin/env python3
"""Stationary taught bottle pick. Use only a profile recorded on the same robot."""
import argparse
from collections import deque
from contextlib import contextmanager
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import tf2_ros

from arm_control import Arm, IDS, ROOT, Station, emit, hold, identity, load_config, move, port
from bottle_localize import BottleObserver

PROFILE = ROOT/'bottle_pick_profile.json'
DRAFT = ROOT/'bottle_pick_draft.json'
STOPPED_OPEN = ROOT/'bottle_open_stop.json'
AXES = tuple(range(11,15))
JAW = 15
HOLD_CURRENT = 65
MAX_STEP = 64
TEACH_STAGES = ('jaw-open','jaw-closed','hover','step','seal')
VISION_TOLERANCE = .018
MODE5_REGISTER_BOUNDS = (-1048575, 1048575)
MAX_JAW_TRAVEL = 2400
SLOW_SPEED = 9


def release_timeout(distance, timed):
    # XM430, velocity profile: 0.229 rpm/unit, 4096 counts/revolution.
    # Allow for acceleration and settling, only while progress is observed.
    if timed:
        return 6.0
    counts_per_second = SLOW_SPEED * .229 * 4096 / 60
    return min(11., max(6., distance / counts_per_second + 1.5))


def arm_bounds(arm):
    modes = getattr(arm, 'operating_modes', {})
    sample = arm.sample() if any(modes.get(i, 3) == 5 for i in IDS) else None
    bounds = {}
    for i in IDS:
        if modes.get(i, 3) == 5:
            anchor = sample[i]['pos']
            reg_low, reg_high = MODE5_REGISTER_BOUNDS
            if type(anchor) is not int or not reg_low <= anchor <= reg_high:
                raise RuntimeError(f'{i} 号舵机位置读数无效')
            bounds[i] = (max(reg_low, anchor - MAX_JAW_TRAVEL), min(reg_high, anchor + MAX_JAW_TRAVEL))
        else:
            low, high = arm.read(i, 52, 4), arm.read(i, 48, 4)
            if not 0 <= low < high <= 4095 or high - low <= 16:
                raise RuntimeError(f'{i} 号舵机行程配置无效')
            bounds[i] = (low + 8, high - 8)
    return bounds


def state_ticks(state):
    return {str(i): state[i]['pos'] for i in IDS}


def binding_for(config):
    return {key:config[key] for key in ('mac','serial','modes','offsets')}


def read_record(path, binding):
    if not path.is_file():
        raise RuntimeError(f'本车没有 {path.name}。请现场示教并验收本车路径。')
    data=json.loads(path.read_text(encoding='utf-8'))
    if data.get('version')!=1 or data.get('binding')!=binding:
        raise RuntimeError('抓取标定与本车身份、舵机模式或零点不匹配')
    return data


def save_record(path, data):
    pending=path.with_suffix('.pending')
    pending.write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    os.replace(pending,path)


def boot_id():
    # The host and the arm have independent power. This detects a host reboot;
    # always compare the jaw's raw signed reading separately, never modulo 4096.
    value=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    if not value:
        raise RuntimeError('无法核对车载系统启动标识')
    return value


def read_draft(binding):
    record=read_record(DRAFT,binding)
    if record.get('boot_id')!=boot_id():
        raise ValueError('草稿的启动标识已变化或缺失。请现场复核空爪开度，重新记录 jaw-open')
    return record


def backup(path):
    if path.exists():
        path.with_suffix(f'.bak.{time.time_ns()}.json').write_bytes(path.read_bytes())


def pose_from(record):
    if set(record)!=set(map(str,IDS)) or any(type(v) is not int for v in record.values()):
        raise ValueError('记录的五个关节位置不完整')
    return tuple(record[str(i)] for i in IDS)


def validate_jaw(record, bounds):
    opening,closed=record.get('jaw_open'),record.get('jaw_closed')
    if opening is None or closed is None:
        raise ValueError('请依次记录空爪开位 jaw-open 和空爪闭位 jaw-closed')
    lower,upper=bounds[JAW]
    reg_low,reg_high=MODE5_REGISTER_BOUNDS
    if (type(opening) is not int or type(closed) is not int
            or not reg_low<=opening<=reg_high or not reg_low<=closed<=reg_high
            or not lower<=opening<=upper or not lower<=closed<=upper):
        raise ValueError('夹爪开位或空爪闭位超出舵机范围')
    if not 65<=abs(closed-opening)<=2300:
        raise ValueError('空爪开闭跨度无效，请重新测量')
    return opening,closed,1 if closed>opening else -1


def changed_axis(before, after):
    diffs=[(motor,after[j]-before[j]) for j,motor in enumerate(AXES)]
    motor,delta=max(diffs,key=lambda p:abs(p[1]))
    if not 6<=abs(delta)<=MAX_STEP or any(abs(d)>8 for i,d in diffs if i!=motor):
        raise ValueError('相邻示教点需为一次单关节短步（6–64 刻度）。换轴前先记录。')
    return motor


def in_pick_region(target):
    x,y,z=(target[k] for k in 'xyz')
    return (.19 < x < .55 and abs(y) < .25 and -.15 < z < .35
            and target.get('frame')=='base_link' and target.get('point_type')=='bottle_surface')


def mission_window(target):
    """Apply the same bounds as bottle_mission.cycle before teaching a descent."""
    if not in_pick_region(target):
        raise ValueError('三维目标来源或范围不符')
    x,y=target['x'],target['y']
    ok=.275<=x<=.325 and abs(y)<=.075
    emit('【第 6 关示教窗口】'+('范围内' if ok else '需调整瓶子后复测'),
         forward_cm=round(x*100,2),left_cm=round(y*100,2),
         forward_range_cm=[27.5,32.5],max_lateral_cm=7.5)
    return ok


def validate_profile(record, bounds):
    if record.get('sealed') is not True:
        raise ValueError('本车抓取路径尚未完成现场验收')
    return validate_route(record,bounds)


def validate_route(record, bounds):
    opening,closed,direction=validate_jaw(record,bounds)
    if not record.get('target') or not record.get('poses'):
        raise ValueError('请先在开爪高位记录 hover，再逐点记录 step')
    if not in_pick_region(record['target']):
        raise ValueError('示教目标须是车头近距范围内的三维瓶身点')
    route=[pose_from(p) for p in record['poses']]
    if not 2<=len(route)<=41:
        raise ValueError('示教路径需要 1–40 个短步')
    if any(any(not bounds[i][0]<=v<=bounds[i][1] for i,v in zip(IDS,pose)) for pose in route):
        raise ValueError('路径含舵机配置范围外的位置')
    if any(not MODE5_REGISTER_BOUNDS[0]<=p[4]<=MODE5_REGISTER_BOUNDS[1] for p in route):
        raise ValueError('路径含舵机配置范围外的位置')
    if any(abs(p[4]-opening)>12 for p in route):
        raise ValueError('示教进爪和回抬期间夹爪必须保持在记录开位')
    moves=[]
    # Only commands for the axis actually taught. Small passive drift is allowed
    # in the measurements, and is checked again during the live execution.
    for a,b in zip(route,route[1:]):
        motor=changed_axis(a,b)
        moves.append((motor,b[motor-11]))
    return route,moves,opening,closed,direction


class DepthUnavailable(RuntimeError):
    """A fresh three-frame fix could not be obtained. No motion is retried."""


class CameraSilent(RuntimeError):
    """Only raised for a continuous loss of both camera streams."""


def vision_problem(node, observer, rgb_ns, since):
    from rgbd_check import timestamp
    now=node.get_clock().now().nanoseconds
    def fresh(ns):
        return ns>since and -400_000_000<now-ns<2_000_000_000
    depth=any(fresh(timestamp(msg)) for msg in observer.depths)
    atlas=any(fresh(ns) for ns in observer.atlas_frames)
    rgb=fresh(rgb_ns) or atlas
    if not rgb and not depth:
        return 'OAK-D 彩色图和深度图均中断，请检查相机 USB 连接与供电'
    if not depth:
        return '有彩色图，缺少实时深度图，请检查 RgbdCheck 和近距 RGB-D 模式'
    if not rgb:
        return '有深度图，缺少实时彩色图，请检查 OAK-D 彩色预览'
    if not node.count_publishers('/atlas/yolo/detections'):
        return '相机有图，Atlas 识别桥未运行，请启动 AtlasStart -NearView'
    if not atlas:
        return '相机有图，Atlas 识别桥在线，未收到新鲜推理结果，请检查 AtlasCheck 和推理连接'
    return observer.problem or '瓶身深度不一致或有效帧不足'


def observe(station, *, timeout=15., detect_outage=False):
    from rgbd_check import TOPICS, timestamp, qos_profile_sensor_data
    buffer=tf2_ros.Buffer()
    listener=tf2_ros.TransformListener(buffer,station.node)
    observer=BottleObserver(station.node,buffer,depth_only=True)
    observer.label_band=True
    observer.placed_bottle=isinstance(station,PlaceBack)
    observer.accept_depth=lambda x,y,z: in_pick_region(dict(x=x,y=y,z=z,frame='base_link',point_type='bottle_surface'))
    since=station.node.get_clock().now().nanoseconds
    rgb_ns=0
    def rgb_frame(msg):
        nonlocal rgb_ns
        rgb_ns=timestamp(msg)
    deadline=time.monotonic()+timeout
    silence_start=time.monotonic()
    saw_outside_target=False
    try:
        observer.subscriptions.append(station.node.create_subscription(
            *TOPICS['rgb'],rgb_frame,qos_profile_sensor_data))
        while time.monotonic()<deadline:
            rclpy.spin_once(station.node, timeout_sec=.07)
            station.verify()
            target=observer.confirmed(since,require_depth=True,tolerance=VISION_TOLERANCE)
            if target:
                if in_pick_region(target):
                    emit('【三维定位】近距瓶身深度通过', **target)
                    return target
                saw_outside_target=True
            if detect_outage:
                newest=max(rgb_ns, timestamp(observer.depths[-1]) if observer.depths else 0,
                           observer.atlas_frames[-1] if observer.atlas_frames else 0)
                if newest>since and abs(station.node.get_clock().now().nanoseconds-newest)<1_000_000_000:
                    silence_start=time.monotonic()
                elif time.monotonic()-silence_start>=6.:
                    raise CameraSilent('连续 6 秒没有新的彩色图或深度图')
        if saw_outside_target:
            raise RuntimeError('只确认了抓取范围外的瓶子。请检查车头近处瓶身是否被裁掉或遮挡')
        raise DepthUnavailable('未取得连续三帧稳定瓶身深度：'+vision_problem(station.node,observer,rgb_ns,since))
    finally:
        listener.unregister()
        for sub in observer.subscriptions:
            station.node.destroy_subscription(sub)


def prepare_target(station):
    # Only the separate, non-actuating pre-GO process can reset the camera.
    try:
        return observe(station,detect_outage=True)
    except CameraSilent as exc:
        emit('【相机】'+str(exc)+'，检查相机服务')
    from rgbd_enable import trigger
    station.verify()
    emit('【相机】正在重启 OAK-D 一次，等待新的 RGB-D 和 Atlas 数据')
    try:
        trigger(station.node,'stop_camera')
        trigger(station.node,'start_camera')
    except RuntimeError as exc:
        raise RuntimeError(f'OAK-D 恢复失败，请检查相机驱动及 USB 连接。{exc}') from exc
    station.verify()
    # New subscriptions, TF buffer, time cutoff and three-frame history.
    return observe(station)


def teach_sample(arm, station, bounds):
    for sample in range(2):
        station.verify()
        state=arm.sample(require_torque=True)
        if any(abs(m['goal']-m['pos'])>16 for m in state.values()):
            raise RuntimeError('关节未停稳，先退出键控并等待实际位置稳定')
        if any(not bounds[i][0]<=state[i]['pos']<=bounds[i][1] for i in IDS):
            raise RuntimeError('当前原始位置超出示教行程，请核对关节及 15 号本次上电的读数')
        if sample==0:
            first=state
            time.sleep(.07)
    if any(abs(first[i]['pos']-state[i]['pos'])>8 for i in IDS):
        raise RuntimeError('连续采样期间关节位置发生变化，先检查支撑与其他控制器')
    return state


def require_open_pose(state, pose, opening, point='开爪高位'):
    if abs(state[JAW]['pos']-opening)>12:
        raise RuntimeError('15 号原始读数与示教开位不符。若机械臂重新上电，请先复核开位参考')
    if any(abs(state[i]['pos']-p)>14 for i,p in zip(IDS,pose)):
        raise RuntimeError(f'当前位置偏离示教{point}，请现场检查原路和净空')


def progress(record):
    points=record.get('poses',[])
    if 'jaw_open' not in record:
        hint='空爪张开到能包住瓶身，再输入 jaw-open'
    elif 'jaw_closed' not in record:
        hint='观察空爪缓慢合到闭位，再输入 jaw-closed'
    elif not points:
        hint='回到记录开位，在瓶身上方输入 hover'
    else:
        hint='每个单轴短步后观察并输入 step。完成后用 preview 查看原路，逐步点动退回高位后输入 check'
    emit('【示教进度】'+hint,opening=record.get('jaw_open'),closed=record.get('jaw_closed'),
         steps=max(0,len(points)-1),last=points[-1] if points else None)


def teach(stage, binding, arm, station, bounds, *, for_mission=False):
    if stage not in TEACH_STAGES:
        raise ValueError('未知示教步骤')
    record={} if stage=='jaw-open' else read_draft(binding)
    state=teach_sample(arm,station,bounds)
    measured=state_ticks(state)
    restart=False
    if stage=='jaw-open':
        restart=True
        record=dict(version=1,binding=binding,boot_id=boot_id(),jaw_open=state[JAW]['pos'])
    elif stage=='jaw-closed':
        if 'jaw_open' not in record:
            raise RuntimeError('请先记录空爪开位')
        restart='jaw_closed' in record
        record['jaw_closed']=state[JAW]['pos']
        validate_jaw(record,bounds)
        record.pop('poses',None)
        record.pop('target',None)
    elif stage=='hover':
        opening,_,_=validate_jaw(record,bounds)
        if abs(state[JAW]['pos']-opening)>12:
            raise RuntimeError('夹爪尚未回到记录的开位')
        restart=bool(record.get('poses'))
        record['target']=observe(station)
        if for_mission and not mission_window(record['target']):
            raise ValueError('本次目标在巡航接近范围外，原草稿保留。用 locate 复核。')
        final=teach_sample(arm,station,bounds)
        require_open_pose(final,pose_from(measured),opening)
        actual=state_ticks(final)
        if max(abs(measured[k]-actual[k]) for k in measured)>8:
            raise RuntimeError('采集目标时关节发生变化')
        record['poses']=[actual]
        measured=actual
    elif stage=='step':
        opening,_,_=validate_jaw(record,bounds)
        if not record.get('poses'):
            raise RuntimeError('请先记录高位和目标')
        if len(record['poses'])>=41 or abs(state[JAW]['pos']-opening)>12:
            raise RuntimeError('示教步数超限，或夹爪离开开位')
        record['poses'].append(measured)
        validate_route(record,bounds)
    else:
        route,_,opening,_,_=validate_route(record,bounds)
        require_open_pose(state,route[0],opening)
        backup(PROFILE)
        save_record(PROFILE,{**record,'sealed':True})
        emit('【本车配置已保存】请用 BottlePickCheck 复核',path=str(PROFILE))
        return
    if restart:
        backup(DRAFT)
    save_record(DRAFT,record)
    emit('【示教记录】本步骤只读取位置',stage=stage,pose=measured,points=len(record.get('poses',[])))
    progress(record)


def guided_jog(arm, station, bounds, motor, delta):
    if motor not in IDS or not 6 <= abs(delta) <= (32 if motor != JAW else 24):
        raise ValueError('点动仅支持 11–15 号，单步 6–32 刻度，夹爪最多 24 刻度')
    station.verify()
    state=arm.sample(require_torque=True)
    if any(not bounds[i][0]<=state[i]['pos']<=bounds[i][1] for i in IDS):
        raise RuntimeError('当前原始读数超出示教范围。请核对本次上电后的关节参考')
    position=state[motor]['pos']
    target=position+delta
    lower,upper=bounds[motor]
    if not lower <= target <= upper:
        raise ValueError('点动目标超出舵机行程')
    saved=(arm.read(motor,108,4),arm.read(motor,112,4))
    timed=arm.drive_modes[motor]&4
    try:
        arm.write(motor,108,4,130 if timed else 5)
        arm.write(motor,112,4,550 if timed else 9)
        actual=move(arm,station,motor,target,bounds)
        if abs(actual-target)>12:
            raise RuntimeError(f'{motor} 号点动跟随不足，先现场检查再继续')
    finally:
        try:
            if arm.read(motor,64,1) and not arm.read(motor,70,1):
                arm.write(motor,116,4,arm.read(motor,132,4))
        finally:
            arm.write(motor,108,4,saved[0])
            arm.write(motor,112,4,saved[1])
    emit('【点动结束】观察位置后再发下一步',id=motor,position=actual)


def check_supply(state):
    if min(m['voltage'] for m in state.values())<11.0:
        raise RuntimeError('机械臂带载电压低于 11.0 V，停止')


def recheck_sealed(binding,arm,station,bounds):
    """Validate an already accepted route in memory. Never relabel an old draft."""
    record=read_record(PROFILE,binding)
    if {**read_record(DRAFT,binding),'sealed':True}!=record:
        raise ValueError('草稿与已验收路径不同，禁止跨启动接续')
    plan=validate_profile(record,bounds)
    state=teach_sample(arm,station,bounds)
    check_supply(state)
    require_open_pose(state,plan[0][0],plan[2])
    jaw=state[JAW]
    if jaw['goal']!=plan[2] or abs(jaw['current_ticks'])>=10:
        raise ValueError('请核对 15 号夹爪空载开位和原始目标')
    return record


def trial_check(binding,arm,station,bounds,accepted=None):
    if accepted is None:
        record=read_draft(binding)
        plan=validate_route(record,bounds)
    else:
        record=recheck_sealed(binding,arm,station,bounds)
        if accepted!=(boot_id(),record):
            raise ValueError('本次复核已失效')
        plan=validate_profile(record,bounds)
    route,_,opening,_,_=plan
    def check_start():
        state=teach_sample(arm,station,bounds)
        check_supply(state)
        require_open_pose(state,route[0],opening)
        if accepted and (state[JAW]['goal']!=opening or abs(state[JAW]['current_ticks'])>=10):
            raise RuntimeError('高位复核后夹爪状态变化')
    check_start()
    if not same_target(observe(station),record['target']):
        raise RuntimeError('实物未处于示教位置')
    # Vision may take several seconds. Recheck the actual pose after it returns.
    check_start()
    emit('【试夹预检通过】请现场核对进爪路线及净空',steps=len(route)-1)
    return record,plan


def preview(record,bounds):
    route,moves,_,_,_=validate_route(record,bounds)
    emit('【原路核对】从进爪终点向高位逆序列出实测点。现场逐步核对，保持空爪开位。',
         start=record['poses'][-1],reverse=[dict(point=k,axis=moves[k][0],pose=record['poses'][k])
                  for k in reversed(range(len(route)-1))])


def guide(arm, station, binding, bounds):
    accepted=None
    emit('【重启接续】确认空爪已张开、处于原高位后输入 recheck。仅复核已验收路径，随后可输入 trial。')
    emit('【现场示教】请全程观察。state 读取，locate 核对近处瓶身，j 关节 刻度 点动，jaw-open/jaw-closed/hover/step 记录，progress 看进度，preview 看原路，check 只读预检，trial 首次试夹，q 退出保持。')
    emit('【提示】独立电源重启后先复核 15 号参考。新开位会重建草稿并备份旧版。')
    emit('【巡航任务】用 locate 查看示教窗口。选用 mission-hover 记录高位，可在下探前核对第 6 关范围。')
    while True:
        try:
            parts=input('抓取示教> ').lower().split()
        except EOFError:
            return
        if not parts or parts == ['q']:
            return
        if parts == ['recheck']:
            accepted=None
            try:
                if not live_console():
                    raise ValueError('重启接续只支持现场前台终端')
                record=recheck_sealed(binding,arm,station,bounds)
                accepted=(boot_id(),record)
                emit('【高位复核通过】可输入 trial，抓取前仍将核对瓶身',steps=len(record['poses'])-1)
            except ValueError as exc:
                emit('【复核停止】',reason=str(exc))
        elif parts == ['state']:
            station.verify()
            emit('【关节】',motors=arm.sample())
        elif parts == ['locate']:
            mission_window(observe(station))
        elif len(parts)==3 and parts[0]=='j':
            accepted=None
            try:
                motor,delta=map(int,parts[1:])
            except ValueError:
                emit('【提示】请使用整数关节号和带方向的整数刻度')
                continue
            guided_jog(arm,station,bounds,motor,delta)
        elif len(parts)==1 and parts[0] in (*TEACH_STAGES[:-1],'progress','preview','check','trial','mission-hover'):
            cmd=parts[0]
            if cmd in (*TEACH_STAGES[:-1],'mission-hover'):
                accepted=None
            if cmd!='jaw-open' and not DRAFT.exists():
                progress({})
                continue
            try:
                if cmd=='mission-hover':
                    teach('hover',binding,arm,station,bounds,for_mission=True)
                    continue
                if cmd in TEACH_STAGES[:-1]:
                    teach(cmd,binding,arm,station,bounds)
                    continue
                if cmd=='progress':
                    progress(read_draft(binding))
                    continue
                if cmd=='preview':
                    preview(read_draft(binding),bounds)
                    continue
                record,plan=trial_check(binding,arm,station,bounds,accepted)
                if cmd=='check':
                    continue
            except ValueError as error:
                emit('【请核对示教记录】',reason=str(error))
                continue
            guided_trial(arm,station,record,plan)
            return
        else:
            emit('【提示】可输入 state、locate、j 关节 刻度、jaw-open、jaw-closed、hover、step、progress、preview、check、trial 或 q')


def confirm(arm, station, prompt, expected, contact=None, *, pose=None):
    print(prompt,flush=True)
    deadline=time.monotonic()+30.
    while time.monotonic()<deadline:
        station.verify()
        sample=arm.sample(require_torque=True)
        if contact:
            check_supply(sample)
            contact.check_hold(sample[JAW])
            if pose is not None and any(abs(sample[i]['pos']-p)>14 for i,p in zip(AXES,pose)):
                raise RuntimeError('确认期间机械臂偏离示教高位')
        if select.select([sys.stdin],[],[],.10)[0]:
            return sys.stdin.readline().strip()==expected
    return False


def same_target(current, reference):
    return (current.get('frame')=='base_link' and current.get('point_type')=='bottle_surface'
            and all(abs(current[key]-reference[key])<=limit
                    for key,limit in zip('xyz',(.018,.014,.023))))


class ContactCheck:
    def __init__(self, opening, closed, direction):
        self.opening,self.closed,self.direction=opening,closed,direction
        self.samples=deque(maxlen=5)
        self.contact=None
        self.return_session=None

    def observe(self, motor):
        position,current=motor['pos'],motor['current_ticks']*self.direction
        if (motor['goal']==self.closed and (position-self.opening)*self.direction>=24
                and (self.closed-position)*self.direction>=18 and current>=18):
            self.samples.append(position)
            if len(self.samples)==5 and max(self.samples)-min(self.samples)<=5:
                self.contact=position
                return True
        else:
            self.samples.clear()
        return False

    def check_hold(self, motor):
        if self.contact is None:
            raise RuntimeError('缺少本次稳定夹持记录')
        drift=(motor['pos']-self.contact)*self.direction
        if (motor['goal']!=self.closed or (self.closed-motor['pos'])*self.direction<=10
                or not -12<=drift<=28 or motor['current_ticks']*self.direction<10):
            raise RuntimeError('夹持反馈变化，停止后续动作，请现场指导人员检查')


def follow_step(sample,write_goal,contact,opening,motor,goal,label,expected,carried=False):
    before=sample()
    if any(abs(before[i]['pos']-p)>18 for i,p in zip(AXES,expected)):
        raise RuntimeError(f'{label}前实际姿态偏离示教记录')
    if carried:
        contact.check_hold(before[JAW])
    elif abs(before[JAW]['pos']-opening)>12:
        raise RuntimeError('进爪前夹爪偏离开位')
    first=before[motor]['pos']
    distance=abs(goal-first)
    if distance>MAX_STEP+14:
        raise RuntimeError('实际关节偏离示教步起点，拒绝越步')
    if distance<4:
        return
    write_goal(motor,goal)
    started=time.monotonic()
    low,high=sorted((first,goal))
    while time.monotonic()-started<1.45:
        state=sample()
        if carried:
            contact.check_hold(state[JAW])
        elif abs(state[JAW]['pos']-opening)>12:
            raise RuntimeError('进爪期间夹爪偏离开位')
        if any(abs(state[j]['pos']-before[j]['pos'])>14 for j in AXES if j!=motor):
            raise RuntimeError('非动作关节偏移，已停止')
        pos=state[motor]['pos']
        if not low-10<=pos<=high+10:
            raise RuntimeError('关节超出示教段')
        moved=abs(pos-first)>=4 and (pos-first)*(goal-first)>0
        if time.monotonic()-started>=.58 and abs(pos-goal)<=12 and moved:
            emit('【分步完成】',phase=label,id=motor,target=goal,position=pos,current_ticks=state[motor]['current_ticks'])
            return
        time.sleep(.04)
    raise RuntimeError(f'{motor} 号未跟上本车示教段')


def motion(arm, station, route, moves, opening, closed, direction, bottle_reference, *, trial=False, event=None):
    station.verify()
    initial=arm.sample(require_torque=trial)
    require_open_pose(initial,route[0],opening)
    check_supply(initial)
    if STOPPED_OPEN.exists():
        os.replace(STOPPED_OPEN,STOPPED_OPEN.with_suffix('.expired'))
    original={i:(arm.read(i,108,4),arm.read(i,112,4)) for i in IDS}
    written=set()
    contact=ContactCheck(opening,closed,direction)
    completed=False

    def sample():
        station.verify()
        state=arm.sample(require_torque=True)
        check_supply(state)
        return state

    def write_goal(motor, target):
        written.add(motor)
        arm.write(motor,116,4,target)

    def step(motor, goal, label, expected, carried=False):
        follow_step(sample,write_goal,contact,opening,motor,goal,label,expected,carried)

    try:
        hold(arm)
        require_open_pose(sample(),route[0],opening)
        for i in IDS:
            timed=arm.drive_modes[i]&4
            arm.write(i,108,4,130 if timed else 5)
            arm.write(i,112,4,550 if timed else 9)
        for idx,(motor,target) in enumerate(moves):
            actual=sample()
            if max(abs(actual[i]['pos']-p) for i,p in zip(IDS,route[idx]))>18:
                raise RuntimeError('路径实际姿态偏离示教记录')
            step(motor,target,'进爪',route[idx])
        require_open_pose(sample(),route[-1],opening,'进爪终点')
        if trial and not confirm(arm,station,'确认瓶身在两指之间、手已移开，再输入 CLAMP 执行一次闭爪：','CLAMP'):
            raise RuntimeError('现场未确认，停止闭爪')
        if not same_target(observe(station,timeout=5.),bottle_reference):
            raise RuntimeError('下探后无法复核瓶身位置，停止闭爪')
        state=sample()
        require_open_pose(state,route[-1],opening,'进爪终点')
        arm.write(JAW,102,2,HOLD_CURRENT)
        write_goal(JAW,closed)
        if event is not None:
            event('close_command_ack')
        end=time.monotonic()+5.
        while time.monotonic()<end:
            state=sample()
            if any(abs(state[i]['pos']-p)>16 for i,p in zip(AXES,route[-1])):
                raise RuntimeError('闭爪时手臂偏移')
            if contact.observe(state[JAW]):
                emit('【夹持反馈】',position=contact.contact,current_ticks=state[JAW]['current_ticks'])
                if event is not None:
                    event('grip_feedback',position=contact.contact,current_ticks=state[JAW]['current_ticks'])
                break
            if abs(state[JAW]['pos']-closed)<=10:
                raise RuntimeError('已接近空爪闭位，未确认夹住瓶子，不抬升')
            time.sleep(.07)
        else:
            raise RuntimeError('闭爪未取得稳定夹持反馈，不抬升')
        for index in reversed(range(len(moves))):
            motor,_=moves[index]
            step(motor,route[index][motor-11],'抬升',route[index+1],True)
        state=sample()
        contact.check_hold(state[JAW])
        if max(abs(state[i]['pos']-p) for i,p in zip(AXES,route[0]))>14:
            raise RuntimeError('未确认返回高位')
        completed=True
        emit('【回到示教高位】电机反馈仍有夹持，请现场核对瓶底离地且无滑落',contact_position=contact.contact,
             state=state_ticks(state))
        return contact
    finally:
        if not completed:
            # Preserve a detected grip on interruption; never auto-open at height.
            for i in written:
                if i==JAW and contact.contact is not None:
                    continue
                try:
                    if arm.read(i,64,1) and not arm.read(i,70,1):
                        arm.write(i,116,4,arm.read(i,132,4))
                except (OSError,RuntimeError):
                    emit('【待处理】未确认停止位置',id=i)
        for i,(accel,speed) in original.items():
            try:
                arm.write(i,108,4,accel)
                arm.write(i,112,4,speed)
            except (OSError,RuntimeError):
                emit('【待处理】未恢复控制曲线',id=i)


def live_console():
    if os.name!='posix' or not sys.stdin.isatty() or not sys.stdout.isatty():
        return False
    try:
        fd=sys.stdin.fileno()
        return (os.tcgetpgrp(fd)==os.getpgrp()
                and os.fstat(fd).st_rdev==os.fstat(sys.stdout.fileno()).st_rdev)
    except (OSError,ValueError):
        return False


class TrialStation:
    """Track a single supervised pick from the original odometry frame."""
    def __init__(self,station):
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        self.station=station
        self.node=station.node
        self.origin=None
        self.stamp=None
        self.invalid=False
        self.sub=self.node.create_subscription(Odometry,'/odom',self.update,qos_profile_sensor_data)

    def update(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        pose=msg.pose.pose
        p,q=pose.position,pose.orientation
        frame=(msg.header.frame_id,msg.child_frame_id)
        if (not all(frame) or not all(math.isfinite(n) for n in (p.x,p.y,q.x,q.y,q.z,q.w))
                or not .99<=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<=1.01):
            self.invalid=True
            return
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if self.origin is None:
            self.origin=(frame,p.x,p.y,yaw)
        original,x,y,a=self.origin
        if (frame!=original or math.hypot(p.x-x,p.y-y)>.009
                or abs(math.remainder(yaw-a,2*math.pi))>.025
                or self.stamp is not None and stamp<self.stamp):
            self.invalid=True
        self.stamp=stamp

    def ready(self):
        deadline=time.monotonic()+2.
        while self.stamp is None and time.monotonic()<deadline:
            rclpy.spin_once(self.node,timeout_sec=.05)
        self.verify()

    def verify(self):
        self.station.verify()
        if not live_console():
            raise RuntimeError('现场终端连接变化，保持当前位置')
        if (self.invalid or self.stamp is None
                or not -.3<self.node.get_clock().now().nanoseconds/1e9-self.stamp<.65):
            raise RuntimeError('试夹起点里程计变化或过期，保持当前位置')


def guided_trial(arm,station,record,plan):
    # Only the interactive BottleGuide owns the one-shot return. Neither a
    # saved record nor the automated mission supplies a live contact to it.
    monitor=TrialStation(station) if live_console() else None
    try:
        if monitor:
            monitor.ready()
            station=monitor
        contact=motion(arm,station,*plan,record['target'],trial=True)
        if not confirm(arm,station,'从侧面确认瓶底离地且夹持稳定后输入 LIFTED，直接回车仅保持：',
                       'LIFTED',contact,pose=plan[0][0]):
            emit('【保持】请现场指导人员核查夹持与支撑，保持供电')
            return
        if not record.get('sealed'):
            backup(PROFILE)
            save_record(PROFILE,{**record,'sealed':True})
            emit('【本车示教已保存】',path=str(PROFILE))
        if monitor:
            contact.return_session=monitor
            try:
                PlaceBack(arm,monitor,contact,record,plan).run()
            finally:
                contact.return_session=None
    finally:
        if monitor:
            monitor.node.destroy_subscription(monitor.sub)


def fresh_answer(word,prompt,check):
    """Discard pending terminal input, then read exactly one foreground line."""
    import termios
    if not live_console():
        return False
    fd=sys.stdin.fileno()
    if not termios.tcgetattr(fd)[3]&termios.ICANON:
        return False
    termios.tcflush(fd,termios.TCIFLUSH)
    print(f'{prompt} 输入 {word} 继续，回车或 30 秒超时保持。',flush=True)
    deadline=time.monotonic()+30.
    while time.monotonic()<deadline:
        check()
        if select.select([fd],[],[],.10)[0]:
            answer=os.read(fd,64)
            if answer!=(word+'\n').encode('ascii'):
                return False
            check()
            return live_console() and time.monotonic()<deadline
    return False


class OpeningStop(RuntimeError):
    """Motion was stopped during take-up, before the fingers separated."""


def jaw_trajectory(arm):
    # Arm.sample already reads bytes 64..146. Use the SAME servo response
    # as the position and current, not a second packet from a later instant.
    reader=getattr(arm,'reader',None)
    if reader is not None:
        if not reader.isAvailable(JAW,140,4):
            raise RuntimeError('缺少夹爪同步轨迹')
        raw=reader.getData(JAW,140,4)
    else:
        raw=arm.read(JAW,140,4)
    return raw-(1<<32) if raw>=1<<31 else raw


def guard_opening(first,pos,current,direction,trajectory,limit,elapsed):
    reasons=[]
    if (trajectory-first)*direction>limit+4:
        reasons.append('内部轨迹反向')
    if (pos-first)*direction>4:
        reasons.append('夹爪继续闭合')
    if abs(current)>HOLD_CURRENT+3:
        reasons.append('电流超限')
    if reasons:
        raise OpeningStop(f'松爪初段停止（{"、".join(reasons)}），起点 {first}，实际 {pos}，'
                          f'轨迹 {trajectory}，上次参考 {first+direction*limit}，'
                          f'电流 {current}，用时 {elapsed:.2f} 秒')


class PlaceBack:
    """An optional one-shot continuation. It has no command or file entry point."""
    def __init__(self,arm,station,contact,record,plan):
        self.arm,self.station,self.contact=arm,station,contact
        self.node=station.node
        self.route,self.moves,self.opening,closed,direction=plan
        self.target=record['target']
        if (contact.opening,contact.closed,contact.direction)!=(self.opening,closed,direction):
            raise RuntimeError('夹爪记录与本次试夹不一致')
        self.carrying=True

    def sample(self):
        self.station.verify()
        state=self.arm.sample(require_torque=True)
        check_supply(state)
        if self.arm.read(JAW,102,2)!=HOLD_CURRENT:
            raise RuntimeError('夹爪限流设置发生变化')
        return state

    def check_pose(self,pose):
        state=self.sample()
        if any(abs(state[i]['pos']-p)>14 or abs(state[i]['goal']-state[i]['pos'])>16
               for i,p in zip(AXES,pose)):
            raise RuntimeError('放回期间机械臂偏离示教点或未停稳')
        if self.carrying:
            self.check_contact(state[JAW])
        else:
            require_open_pose(state,pose,self.opening,'放置位置')
            if state[JAW]['goal']!=self.opening or abs(state[JAW]['current_ticks'])>=10:
                raise RuntimeError('请现场检查夹爪开位和接触情况')
        return state

    def check_contact(self,jaw):
        self.contact.check_hold(jaw)

    def verify(self):
        # observe() calls this on every spin while waiting for fresh RGB-D.
        self.check_pose(self.route[-1])

    def bottle_at_origin(self):
        current=observe(self,timeout=5.)
        if (current.get('method')!='aligned_depth' or current.get('frames')!=3
                or not same_target(current,self.target)):
            raise RuntimeError('瓶身三维位置与原放置点不符')
        self.verify()
        self.last_fix=current

    def wait_for_depth(self):
        # Retry only missing observations. Never retry odometry, pose, current
        # or location failures and never replay motor commands.
        for attempt in range(3):
            self.verify()
            try:
                self.bottle_at_origin()
                return
            except DepthUnavailable as exc:
                self.verify()
                if attempt==2:
                    raise
                emit('【视觉等待】'+str(exc)+'。保持姿态，自动重新采集。',attempt=attempt+2)

    def confirmed_at_origin(self,word,prompt):
        for attempt in range(2):
            if word=='SUPPORTED' or attempt:
                self.wait_for_depth()
            if not self.ask(word,prompt,self.route[-1]):
                return False
            try:
                self.bottle_at_origin()
                return True
            except DepthUnavailable as exc:
                self.verify()
                if attempt:
                    raise
                emit('【原位保持】'+str(exc)+'。等待画面重新稳定，请勿移动小车或瓶子。')
        return False

    def ask(self,word,prompt,pose):
        self.check_pose(pose)
        if not fresh_answer(word,prompt,lambda:self.check_pose(pose)):
            emit('【保持】请保留供电，由现场指导人员核查当前位置和夹持情况')
            return False
        self.check_pose(pose)
        return True

    def travel(self,index,destination):
        motor=self.moves[min(index,destination)][0]
        goal=self.route[destination][motor-11]
        self.check_pose(self.route[index])
        with slow_axis(self.arm,motor) as write:
            follow_step(self.sample,write,self.contact,self.opening,motor,goal,
                        '持瓶放回' if self.carrying else '空爪撤回',self.route[index],self.carrying)
        self.check_pose(self.route[destination])

    def open_supported(self):
        with slow_axis(self.arm,JAW) as write:
            before=self.check_pose(self.route[-1])
            timed=self.arm.drive_modes[JAW]&4
            profiled=not timed and getattr(self.arm,'operating_modes',{}).get(JAW)==5
            if profiled:
                # Start on a settled encoder sample, not a transient low reading.
                window=deque([before[JAW]['pos']],maxlen=5)
                for _ in range(12):
                    time.sleep(.04)
                    before=self.check_pose(self.route[-1])
                    window.append(before[JAW]['pos'])
                    if abs(before[JAW]['current_ticks'])>HOLD_CURRENT+3:
                        raise RuntimeError('松爪前电流超限，保持原位')
                    if (len(window)==5 and max(window)-min(window)<=3
                            and window[-1]==sorted(window)[2]
                            and jaw_trajectory(self.arm)==before[JAW]['goal']):
                        break
                else:
                    raise RuntimeError(f'松爪前位置或轨迹尚未稳定，位置 {list(window)}')
            first=before[JAW]['pos']
            best=abs(first-self.opening)
            # XM430 mode 5 can start its opening profile at the old closed
            # setpoint, beyond the actual contact position. Track only that
            # initial take-up. Once past contact, only real jaw motion counts.
            direction=self.contact.direction
            origin=jaw_trajectory(self.arm) if profiled else first
            gap=(origin-first)*direction
            if not 0<=gap<=(self.contact.closed-first)*direction:
                gap=0
            timeout=release_timeout(best+gap,timed)
            emit('【松爪起点】',position=first,goal=self.opening,trajectory=origin,timeout_s=round(timeout,2))
            write(JAW,self.opening)
            start=time.monotonic()
            last_progress=start
            while True:
                state=self.sample()
                now=time.monotonic()
                if any(abs(state[i]['pos']-before[i]['pos'])>14 or abs(state[i]['pos']-p)>14
                       for i,p in zip(AXES,self.route[-1])):
                    raise RuntimeError('开爪期间其他关节偏移')
                pos=state[JAW]['pos']
                if (state[JAW]['goal']!=self.opening
                        or not min(first,self.opening)-10<=pos<=max(first,self.opening)+10):
                    raise RuntimeError('开爪目标或反馈异常')
                remaining=abs(pos-self.opening)
                current=state[JAW]['current_ticks']
                if profiled and (gap>0 or before[JAW]['goal']!=self.contact.closed):
                    trajectory=jaw_trajectory(self.arm)
                    guard_opening(first,pos,current,direction,trajectory,gap,now-start)
                if gap>0:
                    pending=(trajectory-first)*direction
                    if pending<=0 or remaining<=best-4:
                        gap=0
                    elif pending<=gap-4:
                        gap=pending
                        last_progress=now
                if remaining<=best-4:
                    best=remaining
                    last_progress=now
                if now-start>=timeout or (remaining>10 and now-last_progress>=1.2):
                    reason='松爪超时' if now-start>=timeout else '松爪进展不足'
                    raise RuntimeError(f'{reason}，保持当前位置。起点 {first}，目标 {self.opening}，'
                                       f'实际 {pos}，剩余 {remaining}，内部余量 {gap}，电流刻度 {current}，用时 {now-start:.2f} 秒')
                if (now-start>.55 and remaining<=10
                        and (first-pos)*self.contact.direction>=4
                        and abs(current)<10):
                    self.carrying=False
                    emit('【松爪到位】',position=pos,current_ticks=current,elapsed_s=round(now-start,2))
                    return
                time.sleep(.035)

    def run(self):
        if not live_console() or self.contact.return_session is not self.station:
            raise RuntimeError('放回只限本次试夹后的现场终端')
        self.contact.return_session=None
        if not self.ask('PLACE','现场确认原放置点和原路净空，瓶子仍夹稳，手已移开。持瓶沿原路下探。',self.route[0]):
            return
        for k in range(len(self.moves)):
            self.travel(k,k+1)
        self.finish_at_origin()

    def finish_at_origin(self):
        if not self.confirmed_at_origin('SUPPORTED',self.support_prompt):
            return
        try:
            self.open_supported()
        except OpeningStop as exc:
            # slow_axis has already requested a hold. Never retry motion here.
            if type(self) is PlaceBack and isinstance(self.station,TrialStation):
                try:
                    held=self.sample()
                    save_open_stop(held,self.last_fix,str(exc))
                    emit('【已保存松爪中断】现场排查原因后使用 ResumeOpen.ps1 只读复核')
                except (RuntimeError,OSError,ValueError,KeyError) as save_error:
                    emit('【接续记录不可用】',reason=str(save_error))
            raise
        if not self.confirmed_at_origin('CLEAR','确认瓶子独立站稳、两指已与瓶子分离、撤回路径净空且手已移开。空爪沿原路撤回。'):
            return
        for k in reversed(range(len(self.moves))):
            self.travel(k+1,k)
        emit('【原位放回完成】空爪已回到示教高位')

    support_prompt='从侧面确认瓶底已落在原处、放置面能独立承重、手已移开。将张开夹爪。'


def save_open_stop(state,fix,reason):
    if fix.get('frames')!=3 or fix.get('method')!='aligned_depth' or not fix.get('stamp_ns'):
        raise RuntimeError('缺少放置点复核记录')
    save_record(STOPPED_OPEN,dict(boot=boot_id(),stamp=time.time_ns(),reason=reason,
        profile=hashlib.sha256(PROFILE.read_bytes()).hexdigest(),fix=fix,
        goals=[state[i]['goal'] for i in IDS],positions=[state[i]['pos'] for i in IDS]))


class StoppedRelease(PlaceBack):
    """One supervised opening from a stationary hold after a take-up stop."""
    support_prompt=('确认已排除卡阻、机械臂供电连续、原瓶在原处独立站稳且瓶底完全承重，'
                    '开爪范围净空、所有人手已移开。仅张开夹爪。')

    def __init__(self,arm,station,record,plan):
        super().__init__(arm,station,ContactCheck(*plan[2:]),record,plan)
        if not STOPPED_OPEN.is_file():
            raise RuntimeError('没有可接续的松爪中断记录，或该记录已使用')
        self.stop=json.loads(STOPPED_OPEN.read_text(encoding='utf-8'))
        self.check_session()
        goal=self.stop['goals'][-1]
        if (arm.operating_modes[JAW]!=5 or arm.drive_modes[JAW]&4
                or not same_target(self.stop['fix'],self.target)
                or (goal-self.opening)*self.contact.direction<24
                or (self.contact.closed-goal)*self.contact.direction<18):
            raise RuntimeError('中断位置、模式或瓶身不符')

    def check_session(self):
        if (self.stop['boot']!=boot_id() or not 0<=time.time_ns()-self.stop['stamp']<3600*10**9
                or self.stop['profile']!=hashlib.sha256(PROFILE.read_bytes()).hexdigest()):
            raise RuntimeError('松爪接续记录已过期或设备、路径变化')

    def check_contact(self,jaw):
        # The protective hold targets the measured encoder position, not
        # the old closed goal. Never send the closed goal to recreate a grip.
        goal=self.stop['goals'][-1]
        if (jaw['goal']!=goal or abs(jaw['pos']-goal)>4 or abs(jaw['current_ticks'])>16
                or jaw_trajectory(self.arm)!=goal):
            raise RuntimeError(f'夹爪停止位或负载变化，实际 {jaw}')

    def check_pose(self,pose):
        state=super().check_pose(pose)
        if self.carrying and any(state[i]['goal']!=goal or abs(state[i]['pos']-pos)>5
                for i,goal,pos in zip(IDS,self.stop['goals'],self.stop['positions'])):
            raise RuntimeError('与松爪停止时的姿态不符')
        return state

    def bottle_at_origin(self):
        super().bottle_at_origin()
        if (self.last_fix.get('stamp_ns',0)<=self.stop['fix']['stamp_ns']
                or not same_target(self.last_fix,self.stop['fix'])):
            raise RuntimeError('瓶身位置与中断时不符或画面过期')

    def open_supported(self):
        self.check_session()
        self.verify()
        if (not isinstance(self.station,TrialStation) or not live_console()
                or json.loads(STOPPED_OPEN.read_text(encoding='utf-8'))!=self.stop):
            raise RuntimeError('接续记录或现场终端变化')
        os.replace(STOPPED_OPEN,STOPPED_OPEN.with_suffix('.used'))
        super().open_supported()

    def resume(self,operator):
        readings=[]
        for _ in range(12):
            readings.append([v['pos'] for v in self.check_pose(self.route[-1]).values()])
            time.sleep(.06)
        if any(max(v)-min(v)>3 for v in zip(*readings)):
            raise RuntimeError('放置位置不稳定')
        if not operator:
            self.wait_for_depth()
            emit('【接续只读通过】',positions=readings[-1],opening=self.opening)
            return
        if not isinstance(self.station,TrialStation) or not live_console():
            raise RuntimeError('请使用现场前台终端')
        self.finish_at_origin()


@contextmanager
def slow_axis(arm,motor):
    original=arm.read(motor,108,4),arm.read(motor,112,4)
    timed=arm.drive_modes[motor]&4
    written=False
    def write(axis,goal):
        nonlocal written
        if axis!=motor or written:
            raise RuntimeError('只允许当前示教段的单轴目标')
        written=True
        arm.write(axis,116,4,goal)
    try:
        arm.write(motor,108,4,130 if timed else 5)
        arm.write(motor,112,4,550 if timed else SLOW_SPEED)
        yield write
    except BaseException:
        if written and arm.read(motor,64,1) and not arm.read(motor,70,1):
            arm.write(motor,116,4,arm.read(motor,132,4))
        raise
    finally:
        arm.write(motor,108,4,original[0])
        arm.write(motor,112,4,original[1])


def run(args):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station=Station()
    arm=None
    try:
        resume=getattr(args,'resume_open',None)
        if resume and identity()!='02:00:00:00:00:03':
            raise RuntimeError('接续仅用于第 3 组本车')
        if resume=='operator' or (args.guide or args.apply) and identity()=='02:00:00:00:00:03':
            station.require_off_dock()
        station.ready()
        with (ROOT/'keyboard.lock').open('a') as lock:
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError('退出其他底盘和机械臂控制后重试') from error
            device=port()
            arm=Arm(device)
            binding=binding_for(load_config(identity(),device,arm))
            bounds=arm_bounds(arm)
            if args.guide:
                return guide(arm,station,binding,bounds)
            if args.teach:
                return teach(args.teach,binding,arm,station,bounds)
            record=read_record(PROFILE,binding)
            route,moves,opening,closed,direction=validate_profile(record,bounds)
            if resume:
                if {**read_record(DRAFT,binding),'sealed':True}!=record:
                    raise RuntimeError('草稿与验收路径不一致')
                operator=resume=='operator'
                monitor=TrialStation(station) if operator else station
                if operator:
                    monitor.ready()
                task=StoppedRelease(arm,monitor,record,(route,moves,opening,closed,direction))
                return task.resume(operator)
            target=prepare_target(station) if args.prepare else observe(station)
            if not same_target(target,record['target']):
                delta=[round((target[k]-record['target'][k])*1000,1) for k in 'xyz']
                raise RuntimeError(f'瓶身偏离示教位置，前、左、上偏差 {delta} 毫米，允许 ±[18, 14, 23] 毫米')
            current=arm.sample()
            check_supply(current)
            require_open_pose(current,route[0],opening)
            emit('【抓取检查通过】',segments=len(moves),apply=args.apply)
            if args.apply:
                motion(arm,station,route,moves,opening,closed,direction,record['target'])
    finally:
        if arm:
            arm.port.closePort()
        station.node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--apply',action='store_true')
    group.add_argument('--prepare',action='store_true',help='Check the pick and recover a stalled camera once before GO')
    group.add_argument('--teach',choices=TEACH_STAGES)
    group.add_argument('--guide',action='store_true')
    group.add_argument('--resume-open',choices=('check','operator'))
    args=parser.parse_args()
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    try:
        run(args)
    except KeyboardInterrupt:
        emit('【停止】已结束抓取流程，请现场确认当前位置和夹持')
        raise SystemExit(130)
    except (RuntimeError,OSError,ValueError,KeyError,TypeError) as exc:
        emit('【停止】',reason=str(exc))
        raise SystemExit(2)
