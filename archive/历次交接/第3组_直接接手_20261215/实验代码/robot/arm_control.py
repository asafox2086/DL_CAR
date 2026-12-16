#!/usr/bin/env python3
"""Portable XM430 arm commissioning, recorded home and continuous keyboard control."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from arm_keyboard import Arm, Base, IDS, KEYS, ROOT

CONFIG = ROOT/'arm_config.json'


def emit(message, **values):
    print(message, json.dumps(values, ensure_ascii=False), flush=True)


def identity():
    recorded = json.loads((ROOT/'identity.json').read_text())
    mac = Path('/sys/class/net/wlan0/address').read_text().strip()
    if recorded['wlan_mac'] != mac or str(recorded['domain']) != os.getenv('ROS_DOMAIN_ID','0'):
        raise RuntimeError('当前设备与本车部署记录不一致，请重新检查部署')
    return mac


def port():
    devices = list(Path('/dev/serial/by-id').glob('usb-FTDI*'))
    if len(devices) != 1:
        raise RuntimeError('需要一个 FTDI 舵机转接板，当前数量 '+str(len(devices)))
    return devices[0]


class Station(Base):
    def require_off_dock(self):
        """Subscribe before arming. Never clear or acknowledge hardware events."""
        from irobot_create_msgs.msg import DockStatus,HazardDetectionVector
        from rclpy.qos import qos_profile_sensor_data
        self.motion_gates={}
        def update(key,clear):
            self.motion_gates[key]=(time.monotonic(),clear)
        self.node.create_subscription(DockStatus,'/dock_status',
            lambda m:update('dock',not m.is_docked),qos_profile_sensor_data)
        self.node.create_subscription(HazardDetectionVector,'/hazard_detection',
            lambda m:update('hazards',not m.detections),qos_profile_sensor_data)

    def verify(self):
        for _ in range(40):
            rclpy.spin_once(self.node,timeout_sec=0)
        super().verify()
        if hasattr(self,'motion_gates'):
            for name,max_age in (('dock',3.),('hazards',1.2)):
                stamp,clear=self.motion_gates.get(name,(0,False))
                if time.monotonic()-stamp>max_age:
                    raise RuntimeError('缺少最新状态 '+name)
                if not clear:
                    raise RuntimeError('底盘仍在座' if name=='dock' else '底盘触边或其他事件仍在上报')

    def ready(self):
        end = time.monotonic()+15
        reason=''
        while time.monotonic()<end:
            rclpy.spin_once(self.node,timeout_sec=.03)
            try:
                self.verify()
                return
            except RuntimeError as exc:
                reason=str(exc)
                if reason=='底盘仍在座':
                    raise
        raise RuntimeError(reason or '底盘没有新鲜的静止里程计，或另有控制器在发速度')


def load_config(mac, device, arm):
    if not CONFIG.is_file():
        raise RuntimeError('首次使用先运行 ArmSetup，在本车保存并实测归位姿态')
    config=json.loads(CONFIG.read_text())
    if config.get('mac') != mac or config.get('serial') != device.name:
        raise RuntimeError('本车配置与实际车身或转接板不一致，重新执行本车配置')
    if config.get('version') != 1 or set(config['home']) != set(map(str,IDS)):
        raise RuntimeError('本车配置缺失或版本不兼容')
    if config['modes'] != {str(i):arm.drive_modes[i] for i in IDS}:
        raise RuntimeError('驱动模式已变化，需要重新验收')
    for i in IDS:
        lo,hi=config['limits'][str(i)]
        home=config['home'][str(i)]
        if i == 15:
            valid_range=-1048575<=lo<home<hi<=1048575
        else:
            valid_range=0<=lo<home<hi<=4095
        if not valid_range or hi-lo>100:
            raise RuntimeError('归位范围无效')
        if arm.read(i,20,4) != config['offsets'][str(i)]:
            raise RuntimeError('舵机零点偏置已变化')
    return config


def hold(arm):
    data=arm.sample()
    if len({s['torque'] for s in data.values()})!=1:
        raise RuntimeError('各轴使能状态不一致')
    if all(s['torque'] for s in data.values()):
        if any(abs(s['goal']-s['pos'])>24 for s in data.values()):
            raise RuntimeError('仍有未完成的关节目标，请先停止原控制')
        return data
    for i in IDS:
        arm.write(i,108,4,180 if arm.drive_modes[i]&4 else 3)
        arm.write(i,112,4,700 if arm.drive_modes[i]&4 else 3)
        position=data[i]['pos']
        if arm.operating_modes[i] == 3:
            # With torque off, XM430 Position Control reports a signed
            # multi-turn counter. Restore the equivalent single-turn angle.
            position %= 4096
        else:
            # The SDK serializes unsigned integers; encode signed goal values
            # as their 32-bit two's-complement register representation.
            position &= 0xffffffff
        arm.write(i,116,4,position)
    arm.write(15,102,2,65)
    for i in IDS:
        if not data[i]['torque']:
            arm.write(i,64,1,1)
    return arm.sample(require_torque=True)


def lock_positions(arm):
    for i in IDS:
        try:
            if arm.read(i,64,1) and not arm.read(i,70,1):
                arm.write(i,116,4,arm.read(i,132,4))
        except RuntimeError:
            pass


def move(arm, station, motor, target, limits, released=None):
    before=arm.sample(require_torque=True)
    start=before[motor]['pos']
    if not limits[motor][0]<=target<=limits[motor][1]:
        raise RuntimeError('目标超过本车实测范围')
    station.verify()
    arm.write(motor,116,4,target)
    end=time.monotonic()+1.6
    try:
        while time.monotonic()<end:
            station.verify()
            data=arm.sample(require_torque=True)
            if any(not limits[i][0]-5<=m['pos']<=limits[i][1]+5 for i,m in data.items()):
                raise RuntimeError('关节离开本车范围')
            if any(abs(data[i]['pos']-before[i]['pos'])>12 for i in IDS if i!=motor):
                raise RuntimeError('非主动关节位置变化')
            if released and released():
                break
            time.sleep(.025)
        actual=arm.sample(require_torque=True)[motor]['pos']
        if released:
            arm.write(motor,116,4,actual)
        if not released and abs(target-start)>10 and (actual-start)*(1 if target>start else -1)<4:
            raise RuntimeError(f'{motor} 号在该方向未移动，目标 {target}，实际 {actual}')
        emit('【反馈】',id=motor,before=start,target=target,actual=actual,error=target-actual)
        return actual
    except BaseException:
        lock_positions(arm)
        raise


def setup(arm, station, mac, device, *, save=True):
    if CONFIG.exists():
        raise RuntimeError('已有本车配置，保留原记录；重新标定需先由维护人员归档旧配置')
    station.verify()
    data=hold(arm)
    home={i:m['pos'] for i,m in data.items()}
    limits={i:((p-36,p+36) if arm.operating_modes[i] == 5
               else (max(0,p-36),min(4095,p+36))) for i,p in home.items()}
    if any(hi-lo!=72 for lo,hi in limits.values()):
        raise RuntimeError('起点接近编码器行程边缘，不能完成双向验收')
    observed={}
    for i in IDS:
        endpoints=[]
        for target in (home[i]+30,home[i]-30,home[i]):
            actual=move(arm,station,i,target,limits)
            endpoints.append(actual)
        if not min(endpoints)<endpoints[-1]<max(endpoints):
            raise RuntimeError(f'{i} 号双向范围未验收')
        if abs(endpoints[-1]-home[i])>12:
            raise RuntimeError(f'{i} 号回到初始位置误差过大')
        observed[str(i)]=endpoints
    final=checked_home(arm,station,{str(i):p for i,p in home.items()})
    # The profile stores measured recovery corridors, not a previous vehicle's pose.
    config=dict(version=1,mac=mac,serial=device.name,
                modes={str(i):arm.drive_modes[i] for i in IDS},
                offsets={str(i):arm.read(i,20,4) for i in IDS},
                home={str(i):final[i]['pos'] for i in IDS},
                limits={str(i):[min(observed[str(i)])-10,max(observed[str(i)])+10] for i in IDS},
                tests=observed)
    if not save:
        return config
    tmp=CONFIG.with_suffix('.pending')
    tmp.write_text(json.dumps(config,indent=2)+'\n')
    tmp.replace(CONFIG)
    emit('【配置完成】已保存本车归位与键控范围',path=str(CONFIG))


def teach(arm,station,mac,device):
    if CONFIG.exists():
        raise RuntimeError('本车已有配置，保留现有路径')
    current=hold(arm)
    start={str(i):s['pos'] for i,s in current.items()}
    steps=[]
    keys=Keys(True)
    emit('【就绪】首次路径示教，按住 1–0 小步调节，松键停。Q 开始五轴验收，Ctrl+C 中止。请全程观察空臂。')
    while not keys.closed:
        station.verify()
        key=keys.read()
        if not key or keys.closed:
            time.sleep(.03)
            continue
        i,direction=KEYS[key]
        modes=getattr(arm,'operating_modes',{})
        current=arm.sample(require_torque=True)
        position=current[i]['pos']
        target=position+direction*24
        if modes.get(i,3)==5:
            low=max(-1048575,start[str(i)]-2400)
            high=min(1048575,start[str(i)]+2400)
            if not low<=target<=high:
                raise RuntimeError('接近硬件行程边缘')
        else:
            low=arm.read(i,52,4)
            high=arm.read(i,48,4)
            if not low+8<=target<=high-8:
                raise RuntimeError('接近硬件行程边缘')
        limits={j:([max(-1048575,m['pos']-32),min(1048575,m['pos']+32)] if modes.get(j,3)==5
                   else [max(0,m['pos']-32),min(4095,m['pos']+32)]) for j,m in current.items()}
        actual=move(arm,station,i,target,limits,released=lambda:keys.read()!=key or keys.closed)
        if abs(actual-position)>=4:
            steps.append([i,actual])
        elif keys.key==key:
            raise RuntimeError('该方向未移动，请松键检查机械干涉')
    if not keys.quit_requested:
        raise RuntimeError('示教中止，保留当前姿态')
    if not steps:
        raise RuntimeError('没有记录到展开路径，尚未保存')
    # Keep reading the relay during the ~24 s acceptance sweep. A disconnect
    # or cancellation must stop the current step and leave no partial config.
    cancel=Keys(True)
    class AcceptanceGuard:
        def verify(self):
            cancel.read()
            if cancel.closed:
                raise RuntimeError('初始位验收中止，保留当前姿态')
            station.verify()
    guard=AcceptanceGuard()
    config=setup(arm,guard,mac,device,save=False)
    values={str(i):[start[str(i)],config['home'][str(i)]] for i in IDS}
    for motor,target in steps:
        values[str(motor)].append(target)
    modes=getattr(arm,'operating_modes',{})
    recovery_limits={}
    for k,v in values.items():
        lo_bound,hi_bound=(-1048575,1048575) if modes.get(int(k),3)==5 else (0,4095)
        recovery_limits[k]=[max(lo_bound,min(v)-18),min(hi_bound,max(v)+18)]
    config['recovery']=dict(start=start,steps=steps,limits=recovery_limits)
    guard.verify()
    tmp=CONFIG.with_suffix('.pending')
    tmp.write_text(json.dumps(config,indent=2)+'\n')
    tmp.replace(CONFIG)
    emit('【路径已保存】下次开机会沿本车记录展开',steps=len(steps))


def checked_home(arm,station,home):
    """All five readings must pass together, including the raw signed jaw."""
    station.verify()
    final=arm.sample(require_torque=True)
    off=[str(i) for i in IDS if abs(final[i]['pos']-home[str(i)])>12]
    if off:
        raise RuntimeError('归位终点误差超过 12 刻度，需复核关节 '+', '.join(off))
    return final


def recorded_home(arm, station, config, apply=True):
    state=arm.sample()
    limits={int(i):v for i,v in config['limits'].items()}
    if any(not limits[i][0]-4<=s['pos']<=limits[i][1]+4 for i,s in state.items()):
        route=config.get('recovery')
        checkpoints=[]
        if route:
            expected=dict(route['start'])
            checkpoints.append((0,dict(expected)))
            for index,(motor,target) in enumerate(route['steps'],1):
                expected[str(motor)]=target
                checkpoints.append((index,dict(expected)))
        matches=[(max(abs(state[i]['pos']-p[str(i)]) for i in IDS),index)
                 for index,p in checkpoints]
        match=min(matches) if matches else (float('inf'),0)
        if match[0]>20:
            raise RuntimeError('当前位置不在本车实测归位起点内，请查看本车归位记录')
        if not apply:
            emit('【通过】本车已登记分段展开路径',steps=route['steps'])
            return
        hold(arm)
        corridor={int(i):v for i,v in route['limits'].items()}
        for motor,target in route['steps'][match[1]:]:
            actual=move(arm,station,motor,target,corridor)
            if abs(actual-target)>18:
                raise RuntimeError(f'{motor} 号展开未到位')
        state=arm.sample(require_torque=True)
        if any(not limits[i][0]-4<=s['pos']<=limits[i][1]+4 for i,s in state.items()):
            raise RuntimeError('展开后未进入本车归位范围')
    if not apply:
        emit('【通过】本车归位条件可用',home=config['home'])
        return
    hold(arm)
    for i in IDS:
        state=arm.sample(require_torque=True)
        target=config['home'][str(i)]
        if abs(state[i]['pos']-target)>3:
            actual=move(arm,station,i,target,limits)
            if abs(actual-target)>12:
                raise RuntimeError(f'{i} 号归位未到位')
    final=checked_home(arm,station,config['home'])
    emit('【归位完成】',actual={i:s['pos'] for i,s in final.items()})


def go_home(arm, station, config, apply=True, force_plan=False):
    from arm_home_planner import plan,steps
    from arm_home_scene import create_checker
    if not force_plan and not (ROOT/'arm_planning_calibration.json').exists():
        try:
            recorded_home(arm,station,config,False)
        except RuntimeError:
            pass
        else:
            return recorded_home(arm,station,config,apply)
    data=arm.sample()
    start=tuple(data[i]['pos'] for i in IDS)
    goal=tuple(config['home'][str(i)] for i in IDS)
    emit('【归位规划】按当前关节位置搜索返回路径，不要求匹配旧路线',start=start,home=goal)
    report=ROOT/'reports'/'arm_home_plan.json'
    report.parent.mkdir(exist_ok=True)
    try:
        valid,bounds=create_checker(ROOT,config,arm,station)
        route=plan(start,goal,bounds,valid,seconds=8.)
    except RuntimeError as exc:
        report.write_text(json.dumps(dict(status='blocked',at=time.time(),start=start,home=goal,reason=str(exc)),ensure_ascii=False)+'\n')
        raise
    report.write_text(json.dumps(dict(status='planned',at=time.time(),start=start,home=goal,route=route),ensure_ascii=False)+'\n')
    emit('【规划通过】已检查关节行程及分段碰撞',waypoints=len(route),preview=not apply)
    if not apply:return
    # A planning-only scene is required; it must not own this serial driver.
    if max(abs(arm.sample()[i]['pos']-start[j]) for j,i in enumerate(IDS))>4:
        raise RuntimeError('规划期间机械臂姿态已改变，请重新规划')
    hold(arm)
    limits={i:bounds[j] for j,i in enumerate(IDS)}
    for motor,target in steps(route,list(IDS)):
        # Re-check live positions and live collision scene before every small step.
        while True:
            state=arm.sample(require_torque=True)
            current=tuple(state[i]['pos'] for i in IDS)
            index=motor-11
            delta=target-current[index]
            if abs(delta)<=12:break
            next_value=current[index]+max(-24,min(24,delta))
            end=list(current);end[index]=next_value
            for k in range(9):
                q=tuple(a+(b-a)*k/8 for a,b in zip(current,end))
                if not valid(q):raise RuntimeError('实时模型不再允许下一步，已停止归位')
            actual=move(arm,station,motor,next_value,limits)
            if abs(actual-next_value)>12:
                raise RuntimeError(f'{motor} 号未跟随规划，停止归位')
    final=checked_home(arm,station,config['home'])
    emit('【归位完成】动态规划返回初始位',actual={i:s['pos'] for i,s in final.items()})


class Keys:
    def __init__(self, continuous):
        self.continuous=continuous
        self.key=None
        self.at=0.
        self.closed=False
        self.quit_requested=False
        self.needs_release=False

    def read(self):
        # Check expiry before processing buffered input. Repeated down events
        # from the same interrupted hold must not resume motion on reconnect.
        if self.continuous and self.key is not None and time.monotonic()-self.at>.22:
            self.key=None
            self.needs_release=True
        if select.select([sys.stdin],[],[],0)[0]:
            raw=os.read(sys.stdin.fileno(),256)
            # A cancellation wins even if it was buffered together with Q.
            if not raw or b'x' in raw.lower():
                self.closed=True
                self.quit_requested=False
                self.key=None
                return None
            for key in raw.decode('ascii',errors='ignore').lower():
                if key=='q':
                    self.closed=True
                    self.quit_requested=True
                    self.key=None
                    break
                elif key in KEYS and not self.needs_release:
                    self.key,self.at=key,time.monotonic()
                elif key in ('s',' '):
                    self.key=None
                    self.needs_release=False
        if self.closed:
            self.key=None
        return self.key


def jog_target(position, direction, bounds, step):
    low,high=bounds
    return max(low,min(high,position+direction*step))


def manual_jog(arm,station,return_limiter=None):
    """Operator-supervised jogging; home acceptance limits are not joint travel limits."""
    keys=Keys(True)
    modes=getattr(arm,'operating_modes',{})
    bounds={}
    for i in IDS:
        if modes.get(i,3)!=5:
            low,high=arm.read(i,52,4),arm.read(i,48,4)
            if not 0<=low<high<=4095 or high-low<=16:
                raise RuntimeError(f'{i} 号舵机行程配置无效')
            bounds[i]=(low+8,high-8)
    data=arm.sample()
    for i in IDS:
        if modes.get(i,3)==5:
            pos=data[i]['pos']
            if type(pos) is not int or not -1048575<=pos<=1048575:
                raise RuntimeError(f'{i} 号舵机位置读数无效')
            bounds[i]=(max(-1048575,pos-2400),min(1048575,pos+2400))
    if any(not bounds[i][0]<=s['pos']<=bounds[i][1] for i,s in data.items()):
        raise RuntimeError('当前位置超出舵机配置行程，不能开始人工键控')
    hold(arm)
    profiles={i:(arm.read(i,108,4),arm.read(i,112,4)) for i in IDS}
    # A fixed goal lets the time-based servo profile finish before it is replaced.
    # Distances are short enough to limit travel on release or loss of the heartbeat.
    step_size={11:36,12:44,13:36,14:36,15:24}
    active=None
    active_commanded=False
    target=None
    reference=None
    must_release=False
    next_step_at=0.
    report_at=0.
    last_requested=None
    pending_stop=None

    def stop_active():
        nonlocal active_commanded,pending_stop
        if active is not None and active_commanded:
            motor=KEYS[active][0]
            if arm.read(motor,64,1) and not arm.read(motor,70,1):
                position=arm.read(motor,132,4)
                arm.write(motor,116,4,position)
                pending_stop=(motor,last_requested,position)
            active_commanded=False

    try:
        for i in IDS:
            timed=arm.drive_modes[i]&4
            arm.write(i,108,4,75 if timed else 3)
            arm.write(i,112,4,300 if timed else 7)
        notice=('【就绪】人工辅助归位，现场选择关节及路径。1–8 只允许趋近本车四轴原位，9/0 锁定。松键或空格停，Q 退出保持。'
                if return_limiter else '【就绪】人工连续键控（固定分步）：按住 1–0 移动，松键或空格停，Q 退出保持。请观察并避开车壳、雷达和线缆。')
        emit(notice,
             limits=bounds,scope='舵机配置行程，操作员观察避障')
        while True:
            station.verify()
            data=arm.sample(require_torque=True)
            key=keys.read()
            if keys.closed:
                return
            now=time.monotonic()
            if key!=active:
                if active_commanded:
                    stop_active()
                    next_step_at=now+.08
                active=key
                target=None
                reference={i:s['pos'] for i,s in data.items()}
            if pending_stop is not None and now>=next_step_at:
                stopped,requested,hold_goal=pending_stop
                held=data[stopped]
                emit('【松键反馈】',id=stopped,step_target=requested,hold_target=hold_goal,
                     position=held['pos'],hold_error=held['pos']-hold_goal)
                pending_stop=None
            if not key:
                must_release=False
                time.sleep(.03)
                continue
            if must_release or now<next_step_at:
                time.sleep(.03)
                continue
            i,direction=KEYS[key]
            if any(not bounds[j][0]-5<=s['pos']<=bounds[j][1]+5 for j,s in data.items()):
                raise RuntimeError('关节离开舵机配置行程')
            if any(abs(data[j]['pos']-reference[j])>18 for j in IDS if j!=i):
                raise RuntimeError('非主动关节位置变化')
            position=data[i]['pos']
            current=data[i]['current_ticks']
            if target is None:
                candidate=jog_target(position,direction,bounds[i],step_size[i])
                if return_limiter is not None:
                    limited,reason=return_limiter(i,position,candidate)
                    if limited is None:
                        if active_commanded:
                            stop_active()
                            next_step_at=now+.08
                        emit('【辅助归位】'+reason,id=i,position=position)
                        must_release=True
                        time.sleep(.03)
                        continue
                    if not 0 < (limited-position)*direction <= (candidate-position)*direction:
                        raise RuntimeError('辅助归位限制值无效')
                    candidate=limited
                if (candidate-position)*direction<=3:
                    emit('【舵机行程边界】松键后可反向操作',id=i,position=position)
                    must_release=True
                else:
                    active_commanded=True
                    last_requested=candidate
                    arm.write(i,116,4,candidate)
                    start,target,started,peak=position,candidate,now,abs(current)
            else:
                peak=max(peak,abs(current))
                progress=(position-start)*direction
                distance=abs(target-start)
                elapsed=now-started
                if progress < -12 or progress > distance+12:
                    raise RuntimeError(f'{i} 号偏离当前分步，已停止键控')
                if elapsed>=.30 and progress>=max(3,round(distance*.60)) and abs(target-position)<=14:
                    if now>=report_at:
                        emit('【连续移动】',id=i,start=start,position=position,target=target,
                             delta=position-start,peak_current_ticks=peak)
                        report_at=now+.45
                    target=None
                elif elapsed>=.85:
                    stop_active()
                    emit('【该步停止】关节跟随不足。请松键检查干涉或负载，再继续操作。',
                         id=i,start=start,position=position,target=target,delta=position-start,
                         current_ticks=current,peak_current_ticks=peak)
                    target=None
                    must_release=True
            time.sleep(.03)
    finally:
        try:
            stop_active()
        finally:
            for i,(acceleration,velocity) in profiles.items():
                try:
                    arm.write(i,108,4,acceleration)
                    arm.write(i,112,4,velocity)
                except (RuntimeError,OSError) as error:
                    emit('【提示】动作参数恢复失败',id=i,reason=str(error))


def keyboard(arm,station,config,continuous):
    # Both public keyboard entries share the same supervised controller.
    return manual_jog(arm,station)


def main(mode=None):
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=('check','setup','teach','home','home-check','home-plan','keyboard','continuous','boot'))
    args=parser.parse_args() if mode is None else argparse.Namespace(mode=mode)
    mode=args.mode
    mac=identity()
    device=port()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station=Station()
    arm=None
    try:
        # Waiting for ROS data must not monopolize the arm port or keyboard lock.
        if mac=='e4:5f:01:cf:19:d6' and mode not in ('check','home-check','home-plan'):
            station.require_off_dock()
        if mode!='check':
            station.ready()
        with (ROOT/'keyboard.lock').open('a') as lock:
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError('机械臂控制被其他键控会话或开机归位占用；请退出旧控制窗口，归位运行中请等待结束，不要删除锁文件') from exc
            arm=Arm(device)
            emit('【检测】五个舵机',serial=device.name,motors=arm.sample())
            if mode=='check':
                load_config(mac,device,arm)
                emit('【通过】本车配置已加载')
                return
            if mode!='check':
                station.verify()
            if mode=='setup':
                setup(arm,station,mac,device)
            elif mode=='teach':
                teach(arm,station,mac,device)
            else:
                config=load_config(mac,device,arm)
                if mode in ('home','home-check','home-plan','boot'):
                    go_home(arm,station,config,mode not in ('home-check','home-plan'),force_plan=mode=='home-plan')
                else:
                    keyboard(arm,station,config,mode=='continuous')
    except BaseException:
        if arm and getattr(arm,'motion_started',False):
            lock_positions(arm)
        raise
    finally:
        if arm:
            arm.port.closePort()
        station.node.destroy_node()
        rclpy.try_shutdown()


def entry(mode=None):
    def stop(*_):
        raise KeyboardInterrupt
    for number in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(number,stop)
    try:
        main(mode)
    except KeyboardInterrupt:
        emit('【结束】已退出，舵机保留保持')
    except (RuntimeError,OSError,ValueError,KeyError) as error:
        emit('【停止】',reason=str(error))
        raise SystemExit(2)


if __name__=='__main__':
    entry()
