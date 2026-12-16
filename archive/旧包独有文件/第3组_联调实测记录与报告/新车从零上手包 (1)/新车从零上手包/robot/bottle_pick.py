#!/usr/bin/env python3
"""Stationary taught bottle pick. Use only a profile recorded on the same robot."""
import argparse
from collections import deque
import fcntl
import json
import os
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
AXES = tuple(range(11,15))
JAW = 15
HOLD_CURRENT = 65
MAX_STEP = 64
TEACH_STAGES = ('jaw-open','jaw-closed','hover','step','seal')
VISION_TOLERANCE = .018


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


def pose_from(record):
    if set(record)!=set(map(str,IDS)) or any(type(v) is not int for v in record.values()):
        raise ValueError('记录的五个关节位置不完整')
    return tuple(record[str(i)] for i in IDS)


def validate_jaw(record, bounds):
    opening,closed=record['jaw_open'],record['jaw_closed']
    lower,upper=bounds[JAW]
    if type(opening) is not int or type(closed) is not int or not lower<=opening<=upper or not lower<=closed<=upper:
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


def validate_profile(record, bounds):
    if record.get('sealed') is not True:
        raise ValueError('本车抓取路径尚未完成现场验收')
    opening,closed,direction=validate_jaw(record,bounds)
    if not in_pick_region(record['target']):
        raise ValueError('示教目标须是车头近距范围内的三维瓶身点')
    route=[pose_from(p) for p in record['poses']]
    if not 2<=len(route)<=41:
        raise ValueError('示教路径需要 1–40 个短步')
    if any(any(not bounds[i][0]<=v<=bounds[i][1] for i,v in zip(IDS,pose)) for pose in route):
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


def observe(station, *, timeout=15.):
    buffer=tf2_ros.Buffer()
    listener=tf2_ros.TransformListener(buffer,station.node)
    observer=BottleObserver(station.node,buffer,depth_only=True)
    observer.accept_depth=lambda x,y,z: in_pick_region(dict(x=x,y=y,z=z,frame='base_link',point_type='bottle_surface'))
    since=station.node.get_clock().now().nanoseconds
    deadline=time.monotonic()+timeout
    saw_outside_target=False
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(station.node, timeout_sec=.07)
            station.verify()
            target=observer.confirmed(since,require_depth=True,tolerance=VISION_TOLERANCE)
            if target:
                if in_pick_region(target):
                    emit('【三维定位】近距瓶身深度通过', **target)
                    return target
                saw_outside_target=True
        if saw_outside_target:
            raise RuntimeError('只确认了抓取范围外的瓶子。请检查车头近处瓶身是否被裁掉或遮挡')
        raise RuntimeError('未取得连续三帧稳定瓶身深度：'+(observer.problem or '深度不一致或识别过期'))
    finally:
        listener.unregister()
        for sub in observer.subscriptions:
            station.node.destroy_subscription(sub)


def teach(stage, binding, arm, station, bounds):
    state=arm.sample(require_torque=True)
    measured=state_ticks(state)
    if any(abs(state[i]['goal']-state[i]['pos'])>16 for i in IDS):
        raise RuntimeError('关节未停稳，先退出键控并等待实际位置稳定')
    record=read_record(DRAFT,binding) if DRAFT.exists() else dict(version=1,binding=binding)
    if stage=='jaw-open':
        record=dict(version=1,binding=binding,jaw_open=state[JAW]['pos'])
    elif stage=='jaw-closed':
        if 'jaw_open' not in record:
            raise RuntimeError('请先记录空爪开位')
        record['jaw_closed']=state[JAW]['pos']
        validate_jaw(record,bounds)
        record.pop('poses',None)
        record.pop('target',None)
    elif stage=='hover':
        opening,_,_=validate_jaw(record,bounds)
        if abs(state[JAW]['pos']-opening)>12:
            raise RuntimeError('夹爪尚未回到记录的开位')
        record['target']=observe(station)
        actual=state_ticks(arm.sample(require_torque=True))
        if max(abs(measured[k]-actual[k]) for k in measured)>8:
            raise RuntimeError('采集目标时关节发生变化')
        record['poses']=[actual]
    elif stage=='step':
        opening,_,_=validate_jaw(record,bounds)
        if not record.get('poses'):
            raise RuntimeError('请先记录高位和目标')
        if len(record['poses'])>=41 or abs(state[JAW]['pos']-opening)>12:
            raise RuntimeError('示教步数超限，或夹爪离开开位')
        changed_axis(pose_from(record['poses'][-1]),pose_from(measured))
        record['poses'].append(measured)
    else:
        record['sealed']=True
        validate_profile(record,bounds)
        if max(abs(a-b) for a,b in zip(pose_from(measured),pose_from(record['poses'][0])))>14:
            raise RuntimeError('需在现场验收夹起并放稳瓶子后，空爪返回已记录高位，再保存标定')
        if PROFILE.exists():
            backup=PROFILE.with_suffix(f'.bak.{time.time_ns()}.json')
            backup.write_bytes(PROFILE.read_bytes())
        save_record(PROFILE,record)
        emit('【本车配置已保存】请用 BottlePickCheck 复核',path=str(PROFILE))
        return
    save_record(DRAFT,record)
    emit('【示教记录】本步骤只读取位置',stage=stage,pose=measured,points=len(record.get('poses',[])))


def guided_jog(arm, station, bounds, motor, delta):
    if motor not in IDS or not 6 <= abs(delta) <= (32 if motor != JAW else 24):
        raise ValueError('点动仅支持 11–15 号，单步 6–32 刻度，夹爪最多 24 刻度')
    station.verify()
    state=arm.sample(require_torque=True)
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


def guide(arm, station, binding, bounds):
    emit('【现场示教】请全程观察。state 读取，locate 核对近处瓶身，j 关节 刻度 点动，jaw-open/jaw-closed/hover/step 记录，trial 首次试夹，q 退出保持。')
    while True:
        try:
            parts=input('抓取示教> ').lower().split()
        except EOFError:
            return
        if not parts or parts == ['q']:
            return
        if parts == ['state']:
            emit('【关节】',motors=arm.sample())
        elif parts == ['locate']:
            observe(station)
        elif len(parts)==3 and parts[0]=='j':
            guided_jog(arm,station,bounds,int(parts[1]),int(parts[2]))
        elif len(parts)==1 and parts[0] in TEACH_STAGES[:-1]:
            teach(parts[0],binding,arm,station,bounds)
        elif parts == ['trial']:
            record=read_record(DRAFT,binding)
            route,moves,opening,closed,direction=validate_profile({**record,'sealed':True},bounds)
            present=arm.sample(require_torque=True)
            if max(abs(present[i]['pos']-p) for i,p in zip(IDS,route[0]))>14:
                raise RuntimeError('请先沿原路回到示教开爪高位，再试夹')
            if not same_target(observe(station),record['target']):
                raise RuntimeError('实物未处于示教位置')
            contact=motion(arm,station,route,moves,opening,closed,direction,record['target'],trial=True)
            if confirm(arm,station,'从侧面确认瓶底离地且夹持稳定后输入 LIFTED，直接回车仅保持：',
                       'LIFTED',contact):
                if PROFILE.exists():
                    PROFILE.with_suffix(f'.bak.{time.time_ns()}.json').write_bytes(PROFILE.read_bytes())
                save_record(PROFILE,{**record,'sealed':True})
                emit('【本车示教已保存】',path=str(PROFILE))
            return
        else:
            emit('【提示】可输入 state、locate、j 12 24、jaw-open、jaw-closed、hover、step、trial 或 q')


def confirm(arm, station, prompt, expected, contact=None):
    print(prompt,flush=True)
    deadline=time.monotonic()+30.
    while time.monotonic()<deadline:
        station.verify()
        sample=arm.sample(require_torque=True)
        if contact:
            contact.check_hold(sample[JAW])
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

    def observe(self, motor):
        position,current=motor['pos'],motor['current_ticks']*self.direction
        if ((position-self.opening)*self.direction>=24
                and (self.closed-position)*self.direction>=18 and current>=18):
            self.samples.append(position)
            if len(self.samples)==5 and max(self.samples)-min(self.samples)<=5:
                self.contact=position
                return True
        else:
            self.samples.clear()
        return False

    def check_hold(self, motor):
        drift=(motor['pos']-self.contact)*self.direction
        if motor['goal']!=self.closed or not -12<=drift<=28 or not 10<=motor['current_ticks']*self.direction:
            raise RuntimeError('夹爪未保持原夹持反馈，停止抬升，请现场稳住瓶子')


def motion(arm, station, route, moves, opening, closed, direction, bottle_reference, *, trial=False, event=None):
    original={i:(arm.read(i,108,4),arm.read(i,112,4)) for i in IDS}
    written=set()
    contact=ContactCheck(opening,closed,direction)
    completed=False

    def sample():
        station.verify()
        state=arm.sample(require_torque=True)
        if min(m['voltage'] for m in state.values())<11.0:
            raise RuntimeError('机械臂带载电压低于 11.0 V，停止')
        return state

    def write_goal(motor, target):
        written.add(motor)
        arm.write(motor,116,4,target)

    def step(motor, goal, label, carried=False):
        before=sample()
        if carried:
            contact.check_hold(before[JAW])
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
            if time.monotonic()-started>=.58 and abs(pos-goal)<=12 and (distance<=12 or (pos-first)*(goal-first)>0):
                emit('【分步完成】',phase=label,id=motor,target=goal,position=pos,current_ticks=state[motor]['current_ticks'])
                return
            time.sleep(.04)
        raise RuntimeError(f'{motor} 号未跟上本车示教段')

    try:
        hold(arm)
        for i in IDS:
            timed=arm.drive_modes[i]&4
            arm.write(i,108,4,130 if timed else 5)
            arm.write(i,112,4,550 if timed else 9)
        for idx,(motor,target) in enumerate(moves):
            actual=sample()
            if max(abs(actual[i]['pos']-p) for i,p in zip(IDS,route[idx]))>18:
                raise RuntimeError('路径实际姿态偏离示教记录')
            step(motor,target,'进爪')
        if trial and not confirm(arm,station,'确认瓶身在两指之间、手已移开，再输入 CLAMP 执行一次闭爪：','CLAMP'):
            raise RuntimeError('现场未确认，停止闭爪')
        if not same_target(observe(station,timeout=5.),bottle_reference):
            raise RuntimeError('下探后无法复核瓶身位置，停止闭爪')
        state=sample()
        if max(abs(state[i]['pos']-p) for i,p in zip(IDS,route[-1]))>14:
            raise RuntimeError('未到达本车进爪终点')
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
            step(motor,route[index][motor-11],'抬升',True)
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


def run(args):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station=Station()
    arm=None
    try:
        station.ready()
        with (ROOT/'keyboard.lock').open('a') as lock:
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError('退出其他底盘和机械臂控制后重试') from error
            device=port()
            arm=Arm(device)
            binding=binding_for(load_config(identity(),device,arm))
            bounds={i:(arm.read(i,52,4)+8,arm.read(i,48,4)-8) for i in IDS}
            if args.guide:
                return guide(arm,station,binding,bounds)
            if args.teach:
                return teach(args.teach,binding,arm,station,bounds)
            record=read_record(PROFILE,binding)
            route,moves,opening,closed,direction=validate_profile(record,bounds)
            target=observe(station)
            if not same_target(target,record['target']):
                raise RuntimeError('瓶身位置离开本车示教范围，保持停车并重新对准')
            current=arm.sample()
            if max(abs(current[i]['pos']-p) for i,p in zip(IDS,route[0]))>14:
                raise RuntimeError('机械臂未处于本车示教的开爪高位')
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
    group.add_argument('--teach',choices=TEACH_STAGES)
    group.add_argument('--guide',action='store_true')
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
