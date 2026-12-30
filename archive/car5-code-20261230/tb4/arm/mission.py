"""Record and replay the local compact-to-hover path, preserving a verified grip."""
from hashlib import sha256
import math
import time

from tb4.arm.controller import Arm, IDS, ROOT, emit, identity, load_config, port
from tb4.arm.pick import (AXES, JAW, MAX_STEP, PROFILE, binding_for, changed_axis, confirm,
                         guided_jog, pose_from, read_record, save_record, state_ticks, validate_profile)


CALIBRATION=ROOT/'mission_arm.json'
DRAFT=ROOT/'mission_arm_draft.json'
APPROVAL=ROOT/'mission_accepted.json'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def route_record(record,bounds,hover,opening):
    release=record['release']
    route=[pose_from(pose) for pose in record['poses']]
    return route,[changed_axis(a,b) for a,b in zip(route,route[1:])],release


class MissionArm:
    def __init__(self):
        device=port()
        self.bus=Arm(device)
        try:
            self.binding=binding_for(load_config(identity(),device,self.bus))
            self.bounds={i:(self.bus.read(i,52,4)+8,self.bus.read(i,48,4)-8) for i in IDS}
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
        if contact:
            contact.check_hold(state[JAW])
        return state

    def load_route(self):
        record=read_record(CALIBRATION,self.binding)
        return route_record(record,self.bounds,self.pick_path[0],self.opening)

    def binding_record(self):
        return dict(version=1,binding=self.binding,pick_sha=self.pick_sha,route_sha=digest(CALIBRATION))

    def teach(self,station):
        emit('【任务示教】j 关节 刻度 点动，start 记录空爪收拢位，step 记录下一点，save 前向米 左向米 保存，q 退出。')
        while True:
            fields=input('任务示教> ').split()
            if not fields or fields==['q']:
                return
            if len(fields)==3 and fields[0]=='j':
                guided_jog(self.bus,station,self.bounds,int(fields[1]),int(fields[2]))
                continue
            station.verify()
            state=self.sample()
            measured=state_ticks(state)
            if fields==['start']:
                save_record(DRAFT,dict(version=1,binding=self.binding,pick_sha=self.pick_sha,poses=[measured]))
                emit('【已记录收拢位】')
                continue
            record=read_record(DRAFT,self.binding)
            if fields==['step']:
                changed_axis(pose_from(record['poses'][-1]),pose_from(measured))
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
            else:
                emit('【提示】可输入 j 12 24、start、step、save 前向米 左向米 或 q')

    def servo_step(self,station,motor,goal,contact=None,opening=False):
        station.verify()
        before=self.sample(contact=contact)
        first=before[motor]['pos']
        old=tuple(self.bus.read(motor,addr,4) for addr in (108,112))
        timed=self.bus.drive_modes[motor]&4
        completed=False
        try:
            self.bus.write(motor,108,4,200 if timed else 5)
            self.bus.write(motor,112,4,800 if timed else 9)
            self.bus.write(motor,116,4,goal)
            start=time.monotonic()
            while time.monotonic()-start<(6. if opening else 1.8):
                station.verify()
                state=self.bus.sample(require_torque=True) if opening else self.sample(contact=contact)
                pos=state[motor]['pos']
                if time.monotonic()-start>.55 and abs(pos-goal)<=10:
                    completed=True
                    return
                time.sleep(.035)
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
