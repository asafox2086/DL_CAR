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
import termios
from contextlib import contextmanager

import rclpy
from rclpy.signals import SignalHandlerOptions
from tb4.hardware.armbus import Arm, Base, IDS, KEYS, ROOT

CONFIG = ROOT/'arm_config.json'


def emit(message, **values):
    print(message, json.dumps(values, ensure_ascii=False), flush=True)


def identity():
    return Path('/sys/class/net/wlan0/address').read_text().strip()


def port():
    devices = list(Path('/dev/serial/by-id').glob('usb-FTDI*'))
    return devices[0]


class Station(Base):
    def verify(self):
        for _ in range(40):
            rclpy.spin_once(self.node,timeout_sec=0)
        super().verify()

    def ready(self):
        end = time.monotonic()+15
        while time.monotonic()<end:
            rclpy.spin_once(self.node,timeout_sec=.03)
            try:
                self.verify()
                return
            except RuntimeError:
                pass


def load_config(mac, device, arm):
    return json.loads(CONFIG.read_text())


def hold(arm):
    data=arm.sample()
    if all(s['torque'] for s in data.values()):
        return data
    for i in IDS:
        arm.write(i,108,4,180 if arm.drive_modes[i]&4 else 3)
        arm.write(i,112,4,700 if arm.drive_modes[i]&4 else 3)
        arm.write(i,116,4,data[i]['pos'])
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
    arm.write(motor,116,4,target)
    end=time.monotonic()+1.6
    try:
        while time.monotonic()<end:
            station.verify()
            data=arm.sample(require_torque=True)
            if released and released():
                break
            time.sleep(.025)
        actual=arm.sample(require_torque=True)[motor]['pos']
        if released:
            arm.write(motor,116,4,actual)
        emit('【反馈】',id=motor,before=start,target=target,actual=actual,error=target-actual)
        return actual
    except BaseException:
        lock_positions(arm)
        raise


def setup(arm, station, mac, device):
    data=hold(arm)
    home={i:m['pos'] for i,m in data.items()}
    limits={i:(max(0,p-36),min(4095,p+36)) for i,p in home.items()}
    observed={}
    for i in IDS:
        endpoints=[]
        for target in (home[i]+30,home[i]-30,home[i]):
            actual=move(arm,station,i,target,limits)
            endpoints.append(actual)
        observed[str(i)]=endpoints
    final=arm.sample(require_torque=True)
    # The profile stores measured recovery corridors, not a previous vehicle's pose.
    config=dict(version=1,mac=mac,serial=device.name,
                modes={str(i):arm.drive_modes[i] for i in IDS},
                offsets={str(i):arm.read(i,20,4) for i in IDS},
                home={str(i):final[i]['pos'] for i in IDS},
                limits={str(i):[min(observed[str(i)])-10,max(observed[str(i)])+10] for i in IDS},
                tests=observed)
    tmp=CONFIG.with_suffix('.pending')
    tmp.write_text(json.dumps(config,indent=2)+'\n')
    tmp.replace(CONFIG)
    emit('【配置完成】已保存本车归位与键控范围',path=str(CONFIG))


def teach(arm,station,mac,device):
    current=hold(arm)
    start={str(i):s['pos'] for i,s in current.items()}
    steps=[]
    keys=Keys(True)
    emit('【就绪】首次路径示教，按住 1–0 小步调节，松键停；Q 完成并验收初始位。请全程观察空臂。')
    while not keys.closed:
        station.verify()
        key=keys.read()
        if not key or keys.closed:
            time.sleep(.03)
            continue
        i,direction=KEYS[key]
        current=arm.sample(require_torque=True)
        position=current[i]['pos']
        target=position+direction*24
        low=arm.read(i,52,4)
        high=arm.read(i,48,4)
        limits={j:[max(0,m['pos']-32),min(4095,m['pos']+32)] for j,m in current.items()}
        actual=move(arm,station,i,target,limits,released=lambda:keys.read()!=key or keys.closed)
        if abs(actual-position)>=4:
            steps.append([i,actual])
    setup(arm,station,mac,device)
    config=json.loads(CONFIG.read_text())
    values={str(i):[start[str(i)],config['home'][str(i)]] for i in IDS}
    for motor,target in steps:
        values[str(motor)].append(target)
    config['recovery']=dict(start=start,steps=steps,
                           limits={i:[max(0,min(v)-18),min(4095,max(v)+18)] for i,v in values.items()})
    tmp=CONFIG.with_suffix('.pending')
    tmp.write_text(json.dumps(config,indent=2)+'\n')
    tmp.replace(CONFIG)
    emit('【路径已保存】下次开机会沿本车记录展开',steps=len(steps))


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
        if not apply:
            emit('【通过】本车已登记分段展开路径',steps=route['steps'])
            return
        hold(arm)
        corridor={int(i):v for i,v in route['limits'].items()}
        for motor,target in route['steps'][match[1]:]:
            actual=move(arm,station,motor,target,corridor)
        state=arm.sample(require_torque=True)
    if not apply:
        emit('【通过】本车归位条件可用',home=config['home'])
        return
    hold(arm)
    for i in IDS:
        state=arm.sample(require_torque=True)
        target=config['home'][str(i)]
        if abs(state[i]['pos']-target)>3:
            actual=move(arm,station,i,target,limits)
    emit('【归位完成】',actual={i:s['pos'] for i,s in arm.sample(require_torque=True).items()})


def go_home(arm, station, config, apply=True, force_plan=False):
    from tb4.arm.planner import plan,steps
    from tb4.arm.scene import create_checker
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
            actual=move(arm,station,motor,next_value,limits)
    final=arm.sample(require_torque=True)
    emit('【归位完成】动态规划返回初始位',actual={i:s['pos'] for i,s in final.items()})


@contextmanager
def terminal_keys():
    fd=sys.stdin.fileno()
    saved=termios.tcgetattr(fd)
    mode=termios.tcgetattr(fd)
    mode[3]=(mode[3] | termios.ISIG) & ~(termios.ICANON | termios.ECHO | termios.ECHONL)
    mode[6][termios.VMIN]=1
    mode[6][termios.VTIME]=0
    try:
        termios.tcsetattr(fd,termios.TCSAFLUSH,mode)
        yield Keys(True)
    finally:
        # A disconnected SSH terminal may already be gone.
        try:
            termios.tcsetattr(fd,termios.TCSAFLUSH,saved)
        except termios.error:
            if os.isatty(fd):
                raise


def keyboard_test():
    with terminal_keys() as keys:
        print("【按键自测】仅显示输入，不连接电机。数字键无需回车，空格停，Q 退出。",flush=True)
        last=None
        while not keys.closed:
            key=keys.read()
            if key!=last:
                print("收到 "+key if key else "停止",flush=True)
                last=key
            time.sleep(.02)


class Keys:
    def __init__(self, continuous):
        self.continuous=continuous
        self.key=None
        self.at=0.
        self.closed=False

    def read(self):
        if select.select([sys.stdin],[],[],0)[0]:
            raw=os.read(sys.stdin.fileno(),256)
            # Stop takes precedence over mixed, pasted or queued input.
            if not raw or b'q' in raw.lower():
                self.closed=True
                self.key=None
            elif len(raw)==1 and chr(raw[0]) in KEYS:
                self.key,self.at=chr(raw[0]),time.monotonic()
            else:
                self.key=None
        if self.continuous and time.monotonic()-self.at>.22:
            self.key=None
        return self.key


def jog_target(position, direction, bounds, step):
    low,high=bounds
    return max(low,min(high,position+direction*step))


def manual_jog(arm,station,keys=None,observe=None):
    """Operator-supervised jogging; home acceptance limits are not joint travel limits."""
    if keys is None:
        keys=Keys(True)
    bounds={}
    for i in IDS:
        low,high=arm.read(i,52,4),arm.read(i,48,4)
        bounds[i]=(low+8,high-8)
    data=arm.sample()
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

    def stop_active():
        nonlocal active_commanded
        if active is not None and active_commanded:
            motor=KEYS[active][0]
            if arm.read(motor,64,1) and not arm.read(motor,70,1):
                position=arm.read(motor,132,4)
                arm.write(motor,116,4,position)
            active_commanded=False

    try:
        for i in IDS:
            timed=arm.drive_modes[i]&4
            arm.write(i,108,4,75 if timed else 3)
            arm.write(i,112,4,300 if timed else 7)
        if isinstance(keys, Keys):
            termios.tcflush(sys.stdin.fileno(),termios.TCIFLUSH)
        emit('【就绪】人工连续键控（固定分步）：按住 1–0 移动，松键或空格停，Q 退出保持。请观察并避开车壳、雷达和线缆。',
             limits=bounds,scope='舵机配置行程，操作员观察避障')
        while True:
            station.verify()
            data=arm.sample(require_torque=True)
            if observe is not None:
                observe(data)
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
            if not key:
                must_release=False
                time.sleep(.03)
                continue
            if must_release or now<next_step_at:
                time.sleep(.03)
                continue
            i,direction=KEYS[key]
            position=data[i]['pos']
            current=data[i]['current_ticks']
            if target is None:
                candidate=jog_target(position,direction,bounds[i],step_size[i])
                if (candidate-position)*direction<=3:
                    emit('【舵机行程边界】松键后可反向操作',id=i,position=position)
                    must_release=True
                else:
                    active_commanded=True
                    arm.write(i,116,4,candidate)
                    start,target,started,peak=position,candidate,now,abs(current)
            else:
                peak=max(peak,abs(current))
                progress=(position-start)*direction
                distance=abs(target-start)
                elapsed=now-started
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
    with terminal_keys() as keys:
        return manual_jog(arm,station,keys=keys)


def main(mode=None):
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=('check','setup','teach','home','home-check','home-plan','keyboard','continuous','boot','key-test'))
    args=parser.parse_args() if mode is None else argparse.Namespace(mode=mode)
    mode=args.mode
    if mode=='key-test':
        return keyboard_test()
    mac=identity()
    device=port()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station=Station()
    arm=None
    try:
        # Waiting for ROS data must not monopolize the arm port or keyboard lock.
        if mode!='check':
            station.ready()
        with (ROOT/'keyboard.lock').open('a') as lock:
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError as exc:
                pass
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
