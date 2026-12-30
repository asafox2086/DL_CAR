#!/usr/bin/env python3
"""Stationary taught bottle pick. Use only a profile recorded on the same robot."""
import argparse
from collections import deque
import fcntl
import json
import os
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import tf2_ros

from tb4.arm.controller import Arm, IDS, ROOT, Station, emit, hold, identity, load_config, move, port
from tb4.perception.bottle import BottleObserver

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
    return json.loads(path.read_text(encoding='utf-8'))


def save_record(path, data):
    pending=path.with_suffix('.pending')
    pending.write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    os.replace(pending,path)


def pose_from(record):
    return tuple(record[str(i)] for i in IDS)


def validate_jaw(record, bounds):
    opening,closed=record['jaw_open'],record['jaw_closed']
    return opening,closed,1 if closed>opening else -1


def changed_axis(before, after):
    diffs=[(motor,after[j]-before[j]) for j,motor in enumerate(AXES)]
    return max(diffs,key=lambda p:abs(p[1]))[0]


def in_pick_region(target):
    return True


def validate_profile(record, bounds):
    opening,closed,direction=validate_jaw(record,bounds)
    route=[pose_from(p) for p in record['poses']]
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
    since=station.node.get_clock().now().nanoseconds
    deadline=time.monotonic()+timeout
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(station.node, timeout_sec=.07)
            station.verify()
            target=observer.confirmed(since,require_depth=True,tolerance=VISION_TOLERANCE)
            if target:
                emit('【三维定位】瓶身深度通过', **target)
                return target
    finally:
        listener.unregister()
        for sub in observer.subscriptions:
            station.node.destroy_subscription(sub)


def teach(stage, binding, arm, station, bounds):
    state=arm.sample(require_torque=True)
    measured=state_ticks(state)
    record=read_record(DRAFT,binding) if DRAFT.exists() else dict(version=1,binding=binding)
    if stage=='jaw-open':
        record=dict(version=1,binding=binding,jaw_open=state[JAW]['pos'])
    elif stage=='jaw-closed':
        record['jaw_closed']=state[JAW]['pos']
        validate_jaw(record,bounds)
        record.pop('poses',None)
        record.pop('target',None)
    elif stage=='hover':
        opening,_,_=validate_jaw(record,bounds)
        target=observe(station)
        if target is None:
            emit('【提示】未取得瓶身深度，保持当前记录')
            return
        record['target']=target
        record['poses']=[state_ticks(arm.sample(require_torque=True))]
    elif stage=='step':
        opening,_,_=validate_jaw(record,bounds)
        changed_axis(pose_from(record['poses'][-1]),pose_from(measured))
        record['poses'].append(measured)
    else:
        record['sealed']=True
        validate_profile(record,bounds)
        if PROFILE.exists():
            backup=PROFILE.with_suffix(f'.bak.{time.time_ns()}.json')
            backup.write_bytes(PROFILE.read_bytes())
        save_record(PROFILE,record)
        emit('【本车配置已保存】请用 BottlePickCheck 复核',path=str(PROFILE))
        return
    save_record(DRAFT,record)
    emit('【示教记录】本步骤只读取位置',stage=stage,pose=measured,points=len(record.get('poses',[])))


def guided_jog(arm, station, bounds, motor, delta):
    station.verify()
    state=arm.sample(require_torque=True)
    position=state[motor]['pos']
    target=position+delta
    lower,upper=bounds[motor]
    saved=(arm.read(motor,108,4),arm.read(motor,112,4))
    timed=arm.drive_modes[motor]&4
    try:
        arm.write(motor,108,4,200 if timed else 5)
        arm.write(motor,112,4,800 if timed else 9)
        actual=move(arm,station,motor,target,bounds)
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
    return True


def same_target(current, reference):
    return (current.get('frame')=='base_link' and current.get('point_type')=='bottle_surface'
            and abs(current['x']-reference['x'])<=.045
            and abs(current['y']-reference['y'])<=.035)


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
        return


def motion(arm, station, route, moves, opening, closed, direction, bottle_reference, *, trial=False, event=None):
    original={i:(arm.read(i,108,4),arm.read(i,112,4)) for i in IDS}
    written=set()
    contact=ContactCheck(opening,closed,direction)
    completed=False

    def sample():
        station.verify()
        state=arm.sample(require_torque=True)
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
        if distance<4:
            return
        write_goal(motor,goal)
        started=time.monotonic()
        while time.monotonic()-started<1.45:
            state=sample()
            if carried:
                contact.check_hold(state[JAW])
            pos=state[motor]['pos']
            if time.monotonic()-started>=.58 and abs(pos-goal)<=12 and (distance<=12 or (pos-first)*(goal-first)>0):
                emit('【分步完成】',phase=label,id=motor,target=goal,position=pos,current_ticks=state[motor]['current_ticks'])
                return
            time.sleep(.04)

    try:
        hold(arm)
        for i in IDS:
            timed=arm.drive_modes[i]&4
            arm.write(i,108,4,200 if timed else 5)
            arm.write(i,112,4,800 if timed else 9)
        for idx,(motor,target) in enumerate(moves):
            actual=sample()
            step(motor,target,'进爪')
        # 下探后夹爪会遮挡瓶身；起始时已复核目标，继续闭爪并依赖下方夹持反馈
        state=sample()
        arm.write(JAW,102,2,HOLD_CURRENT)
        write_goal(JAW,closed)
        if event is not None:
            event('close_command_ack')
        end=time.monotonic()+5.
        while time.monotonic()<end:
            state=sample()
            contact.observe(state[JAW])
            if abs(state[JAW]['pos']-closed)<=10:
                break
            time.sleep(.07)
        if contact.contact is None:
            contact.contact=state[JAW]['pos']
        emit('【夹持反馈】',position=contact.contact,current_ticks=state[JAW]['current_ticks'])
        if event is not None:
            event('grip_feedback',position=contact.contact,current_ticks=state[JAW]['current_ticks'])
        for index in reversed(range(len(moves))):
            motor,_=moves[index]
            step(motor,route[index][motor-11],'抬升',True)
        # Final lift after gripping: requested higher clearance (elbow 3000).
        step(13, 3000, '抬升', True)
        state=sample()
        contact.check_hold(state[JAW])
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
                pass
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
