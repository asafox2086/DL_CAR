"""Record and replay the local compact-to-hover path, preserving a verified grip."""
from hashlib import sha256
import math
import select
import sys
import time

from arm_control import Arm, IDS, ROOT, emit, identity, load_config, port
from bottle_pick import (AXES, JAW, MAX_STEP, MODE5_REGISTER_BOUNDS, PROFILE, arm_bounds,
                         binding_for, boot_id, changed_axis, check_supply, confirm, guided_jog,
                         pose_from, read_record, save_record, state_ticks, teach_sample,
                         validate_profile)


CALIBRATION=ROOT/'mission_arm.json'
DRAFT=ROOT/'mission_arm_draft.json'
APPROVAL=ROOT/'mission_accepted.json'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def route_record(record,bounds,hover,opening):
    release=record['release']
    if len(release)!=2 or not all(math.isfinite(n) for n in release) or not .20<=release[0]<=.54 or abs(release[1])>.20:
        raise ValueError('投放点应为本车实测的前向与左向距离，单位米')
    route=[pose_from(pose) for pose in record['poses']]
    if not 2<=len(route)<=81 or max(abs(x-y) for x,y in zip(route[-1],hover))>12:
        raise ValueError('路径需有 1–80 个单轴短步，终点为 BottleGuide 记录的开爪高位')
    if (type(opening) is not int
            or not MODE5_REGISTER_BOUNDS[0]<=opening<=MODE5_REGISTER_BOUNDS[1]
            or not bounds[JAW][0]<=opening<=bounds[JAW][1]):
        raise ValueError('示教点超出关节范围，或空爪离开记录开位')
    for pose in route:
        if (abs(pose[-1]-opening)>10
                or not MODE5_REGISTER_BOUNDS[0]<=pose[-1]<=MODE5_REGISTER_BOUNDS[1]
                or any(not bounds[i][0]<=p<=bounds[i][1] for i,p in zip(IDS,pose))):
            raise ValueError('示教点超出关节范围，或空爪离开记录开位')
    return route,[changed_axis(a,b) for a,b in zip(route,route[1:])],release


class MissionArm:
    def __init__(self):
        device=port()
        self.bus=Arm(device)
        try:
            self.binding=binding_for(load_config(identity(),device,self.bus))
            self.bounds=arm_bounds(self.bus)
            self.pick_sha=digest(PROFILE)
            self.pick=read_record(PROFILE,self.binding)
            self.pick_path,self.pick_moves,self.opening,self.closed,self.direction=validate_profile(self.pick,self.bounds)
        except BaseException:
            self.bus.port.closePort()
            raise

    def close(self):
        self.bus.port.closePort()

    def sample(self,expected=None,contact=None):
        state=self.bus.sample(require_torque=True)
        if min(m['voltage'] for m in state.values())<11.0:
            raise RuntimeError('机械臂带载供电低于 11 V')
        if expected is not None and any(abs(state[i]['pos']-p)>14 for i,p in zip(AXES,expected)):
            raise RuntimeError('机械臂偏离已经记录的位置')
        if contact:
            contact.check_hold(state[JAW])
        elif abs(state[JAW]['pos']-self.opening)>12:
            raise RuntimeError('空爪未保持示教开位')
        return state

    def load_route(self):
        record=read_record(CALIBRATION,self.binding)
        if record['pick_sha']!=self.pick_sha:
            raise RuntimeError('BottleGuide 抓取标定已变化，请重新记录任务路径')
        return route_record(record,self.bounds,self.pick_path[0],self.opening)

    def binding_record(self):
        return dict(version=1,binding=self.binding,pick_sha=self.pick_sha,route_sha=digest(CALIBRATION))

    def teaching_pose(self,station):
        state=teach_sample(self.bus,station,self.bounds)
        check_supply(state)
        if abs(state[JAW]['pos']-self.opening)>10:
            raise RuntimeError('15 号实测位置偏离示教开位，请先核对本次上电的夹爪参考')
        return state_ticks(state)

    def teach(self,station):
        emit('【任务示教】j 关节 刻度 点动 11–14 号，保持空爪开位。start 记录收拢位，step 记录下一点，save 前向米 左向米 保存，Q 退出。')
        while True:
            print('任务示教> ',end='',flush=True)
            # Keep the odometry and safety streams current while the operator
            # inspects the pose. Q and EOF terminate before any new bus access.
            while not select.select([sys.stdin],[],[],.05)[0]:
                station.drive.pump()
                station.node_guard.verify()
            fields=sys.stdin.readline().lower().split()
            if not fields or fields==['q']:
                return
            if len(fields)==3 and fields[0]=='j':
                try:
                    motor,delta=map(int,fields[1:])
                except ValueError:
                    emit('【提示】请使用整数关节号和带方向的整数刻度')
                    continue
                if motor not in AXES:
                    emit('【提示】收拢路径只记录 11–14 号，夹爪保持示教开位')
                    continue
                self.teaching_pose(station)
                guided_jog(self.bus,station,self.bounds,motor,delta)
                self.teaching_pose(station)
                continue
            if fields not in (['start'],['step']) and not (len(fields)==3 and fields[0]=='save'):
                emit('【提示】可输入 j 12 24、start、step、save 前向米 左向米 或 Q')
                continue
            if fields==['start']:
                measured=self.teaching_pose(station)
                save_record(DRAFT,dict(version=1,binding=self.binding,pick_sha=self.pick_sha,
                                       boot_id=boot_id(),jaw_open=self.opening,poses=[measured]))
                emit('【已记录收拢位】')
                continue
            record=read_record(DRAFT,self.binding)
            if (record.get('boot_id')!=boot_id() or record.get('pick_sha')!=self.pick_sha
                    or record.get('jaw_open')!=self.opening):
                raise RuntimeError('草稿启动标识、抓取标定或开位不匹配，请复核收拢位后重新执行 start')
            measured=self.teaching_pose(station)
            if fields==['step']:
                changed_axis(pose_from(record['poses'][-1]),pose_from(measured))
                if len(record['poses'])>=81:
                    raise RuntimeError('短步超过 80 个，请缩短路径或重新示教')
                record['poses'].append(measured)
                save_record(DRAFT,record)
                emit('【已记录】',steps=len(record['poses'])-1,pose=measured)
            elif len(fields)==3 and fields[0]=='save':
                record['release']=list(map(float,fields[1:]))
                route,motors,_=route_record(record,self.bounds,self.pick_path[0],self.opening)
                self.sample(route[-1])
                save_record(CALIBRATION,record)
                emit('【路径已保存】下一步需要首次监督验收。')
                if confirm(self.bus,station,'确认回程和车身四周清空，输入 FOLD 按原路收拢空爪：','FOLD'):
                    self.traverse(station,route[::-1],motors[::-1])
                    emit('【空爪已收拢】')
                return

    def servo_step(self,station,motor,goal,contact=None,opening=False):
        station.verify()
        before=self.sample(contact=contact)
        first=before[motor]['pos']
        distance=abs(goal-first)
        if not opening and distance>MAX_STEP+14:
            raise RuntimeError('任务短步偏离已记录位置')
        if distance<=3:
            if opening:
                raise RuntimeError('夹持位置与开位过近，不能核实放爪过程')
            return
        direction=1 if goal>first else -1
        old=tuple(self.bus.read(motor,addr,4) for addr in (108,112))
        timed=self.bus.drive_modes[motor]&4
        completed=False
        try:
            self.bus.write(motor,108,4,130 if timed else 5)
            self.bus.write(motor,112,4,550 if timed else 9)
            self.bus.write(motor,116,4,goal)
            start=time.monotonic()
            while time.monotonic()-start<(6. if opening else 1.8):
                station.verify()
                state=self.bus.sample(require_torque=True) if opening else self.sample(contact=contact)
                if min(m['voltage'] for m in state.values())<11.0:
                    raise RuntimeError('执行中机械臂供电低于 11 V')
                if any(abs(state[i]['pos']-before[i]['pos'])>14 for i in AXES if i!=motor):
                    raise RuntimeError('任务中非动作关节发生偏移')
                pos=state[motor]['pos']
                if not min(first,goal)-10<=pos<=max(first,goal)+10:
                    raise RuntimeError('实测偏离任务短步范围')
                progress=(pos-first)*direction
                if (time.monotonic()-start>.55 and abs(pos-goal)<=10
                        and progress>=max(3,round(.60*distance))):
                    completed=True
                    return
                time.sleep(.035)
            raise RuntimeError(f'{motor} 号关节未跟上任务目标')
        finally:
            try:
                if not completed and self.bus.read(motor,64,1) and not self.bus.read(motor,70,1):
                    self.bus.write(motor,116,4,self.bus.read(motor,132,4))
            finally:
                self.bus.write(motor,108,4,old[0])
                self.bus.write(motor,112,4,old[1])

    def traverse(self,station,route,motors,contact=None):
        for before,after,motor in zip(route,route[1:],motors):
            self.sample(before,contact)
            self.servo_step(station,motor,after[motor-11],contact)
        self.sample(route[-1],contact)

    def release(self,station,pose,contact):
        self.sample(pose,contact)
        self.servo_step(station,JAW,self.opening,contact,opening=True)
        self.sample(pose)
