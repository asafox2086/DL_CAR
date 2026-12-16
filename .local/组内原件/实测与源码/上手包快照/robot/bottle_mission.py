#!/usr/bin/env python3
"""Bounded patrol, pickup, compact carry and release on the live map."""
import argparse
import fcntl
import json
import math
import signal
import select
import sys
import subprocess
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from arm_control import Station, emit
from auto_survey import ROOT, Survey, corridor_clear, heading, stop, verify_identity, wrap
from bottle_approach import finish_approach
from bottle_localize import BottleObserver, timestamp
from bottle_pick import confirm, motion, same_target, save_record
from mission_arm import APPROVAL, MissionArm
from mission_plan import Grid, inside, local_to_world, rectangle, world_to_local
from mission_report import MissionReport, ignore_event


ZONES=ROOT/'mission_zones.json'


class MissionDrive(Survey):
    def __init__(self):
        super().__init__()
        self.map_source=None
        self.motion_guard=None
        self.last_cells=None
        self.current_grid=None
        self.origin=None
        self.odom_origin=None
        self.travel=0.
        self.deadline=math.inf

    def map_key(self):
        nodes=self.n.get_publishers_info_by_topic('/map')
        if len(nodes)!=1:
            raise RuntimeError('任务需要一个正在更新的 /map 发布者，请检查 SLAM')
        key=bytes(nodes[0].endpoint_gid).hex()
        if not any(bytes(nodes[0].endpoint_gid)) or self.map_source and key!=self.map_source:
            raise RuntimeError('建图会话已经变化，请重新设置区域')
        return key

    def ready_map(self):
        end=time.monotonic()+18
        failure=RuntimeError('未收到实时地图')
        while time.monotonic()<end:
            self.pump()
            try:
                pose=self.pose()
                self.map_source=self.map_key()
                return pose
            except RuntimeError as error:
                failure=error
            time.sleep(.05)
        raise failure

    def plan(self,area):
        self.pose()
        msg=self.grid
        if self.last_cells is not msg or self.current_grid.area!=area:
            self.map_key()
            origin=msg.info.origin
            meta=dict(res=msg.info.resolution,origin=(origin.position.x,origin.position.y,heading(origin.orientation)))
            cells=np.asarray(msg.data,dtype=np.int8).reshape(msg.info.height,msg.info.width)
            self.current_grid=Grid(cells,meta,area)
            self.last_cells=msg
        return self.current_grid

    def readiness(self,command=None):
        issue=super().readiness(command)
        if issue:
            return issue
        if time.monotonic()>=self.deadline:
            raise RuntimeError('本轮任务时间已到，底盘停车，机械臂保持')
        if self.motion_guard:
            self.motion_guard()
        return None

    def step(self,angle,distance):
        if distance and self.travel+distance>8.:
            raise RuntimeError('本轮累计行驶达到 8 米限制')
        if distance and not corridor_clear(self.points(),angle,distance):
            raise RuntimeError('下一段路线被实时雷达阻挡')
        self.travel+=self.segment(angle,distance,self.origin,self.odom_origin,8.)
        self.verify_stopped()


class Parked:
    def __init__(self,drive):
        self.drive=drive
        self.odom=drive.odom
        self.node_guard=Station()
        self.node=self.node_guard.node

    def verify(self):
        self.drive.pump()
        self.node_guard.verify()
        issue=self.drive.readiness()
        if issue:
            raise RuntimeError(issue)
        here=self.drive.odom
        if math.dist(here[:2],self.odom[:2])>.015 or abs(wrap(here[2]-self.odom[2]))>.06:
            raise RuntimeError('机械臂动作期间底盘位置变化，停止并保持夹持')


def ask_rect(label, drive):
    print(f'{label}（x1 y1 x2 y2，以空格隔开，Q 取消）> ',end='',flush=True)
    while True:
        drive.pump()
        if not select.select([sys.stdin],[],[],.08)[0]:
            continue
        value=sys.stdin.readline()
        if not value or value.strip().lower()=='q':
            raise EOFError('已取消选区')
        drive.pump()
        return rectangle(list(map(float,value.split())))


def zones(drive,pose):
    area=ask_rect('巡航范围',drive)
    drop=ask_rect('投放区',drive)
    drive.pump()
    drive.verify_stopped()
    issue=drive.readiness()
    if issue:raise RuntimeError(issue)
    if drive.map_key()!=drive.map_source:
        raise RuntimeError('地图会话已更换，请重新选区')
    if math.dist(drive.pose()[:2],pose[:2])>.04:
        raise RuntimeError('选区时小车位置改变，请停稳后重新选区')
    if not all(inside(area,p) for p in (drop[:2],drop[2:])) or not drive.plan(area).safe(pose):
        raise RuntimeError('投放区要在巡航范围内，小车须位于范围内的已知空地')
    record=dict(map_source=drive.map_source,area=area,drop=drop)
    save_record(ZONES,record)
    emit('【已保存本次建图会话区域】',**record)


def vision_ready(drive,observer):
    end=time.monotonic()+14
    while time.monotonic()<end:
        drive.pump()
        ns=drive.n.get_clock().now().nanoseconds
        if (len(observer.atlas_frames)==2 and ns-observer.atlas_frames[0]<2_400_000_000
                and len(observer.intrinsics)==2 and observer.depths
                and 0<=ns-timestamp(observer.depths[-1])<1_300_000_000):
            return
        time.sleep(.05)
    raise RuntimeError('没有持续更新的 Atlas 图像时间戳或实时深度，请检查 AtlasStart、RgbdNear')


def navigate(drive,area,target,extra_check=lambda:None):
    for _ in range(46):
        drive.pump()
        extra_check()
        pose=drive.pose()
        if math.dist(pose[:2],target)<=.065:
            return
        step=drive.plan(area).next_waypoint(pose,target)
        angle=wrap(math.atan2(step[1]-pose[1],step[0]-pose[0])-pose[2])
        distance=math.dist(step,pose[:2])

        def check():
            extra_check()
            if not drive.plan(area).segment_safe(drive.pose(),step):
                raise RuntimeError('实时地图中的计划路段已经变化')

        drive.motion_guard=check
        try:
            drive.step(angle, distance)
        finally:
            drive.motion_guard=None
    raise RuntimeError('已达本轮导航分段数')


def sight(drive,observer,seconds,locked=None):
    if locked is None:
        observer.accept_depth=None
    else:
        target=world_to_local(drive.pose(),locked)
        observer.accept_depth=lambda x,y,z: math.dist((x,y),target)<.11
    since=drive.n.get_clock().now().nanoseconds
    until=time.monotonic()+seconds
    while time.monotonic()<until:
        drive.pump()
        result=observer.confirmed(since,require_depth=True,tolerance=.018)
        if result:
            point=local_to_world(drive.pose(),(result['x'],result['y']))
            if locked is None or math.dist(point,locked)<.11:
                return point,result
        time.sleep(.04)
    return None


def face(drive,area,angle,extra_check=lambda:None):
    def check():
        extra_check()
        if not drive.plan(area).safe(drive.pose()):
            raise RuntimeError('转向位置缺少已知地图余量')

    drive.motion_guard=check
    try:
        drive.step(wrap(angle-drive.pose()[2]),0.)
    finally:
        drive.motion_guard=None


def stationary_bottle(drive,target):
    """Require the locked bottle edge to recur in distinct stopped scans."""
    before=drive.odom
    until=time.monotonic()+2.
    supports=set()
    stamps=set()
    beams=set()
    while time.monotonic()<until:
        drive.pump()
        issue=drive.readiness()
        if issue:
            raise RuntimeError(issue)
        now=drive.odom
        if math.dist(before[:2],now[:2])>.009 or abs(wrap(now[2]-before[2]))>.025:
            raise RuntimeError('停车复核时车身移动，请重新对准')
        stamp=timestamp(drive.scan)
        if stamp not in stamps:
            stamps.add(stamp)
            points=[(x,y) for x,y in drive.points()
                    if .244<x and abs(x-target['x'])<.043 and abs(y-target['y'])<.042]
            if len(points)>=2:
                supports.add(stamp)
                beams.update(round(math.atan2(y,x)/.009) for x,y in points)
            if len(supports)>=3 and len(beams)>=4:
                return
        time.sleep(.045)
    raise RuntimeError('停车后未在三帧雷达扫描中复核目标瓶身')


def line_up(drive,observer,area,bottle,local_goal,stowed):
    pose=drive.pose()
    if not .38<=math.dist(pose[:2],bottle)<=.64:
        point=drive.plan(area).approach_point(pose,bottle)
        navigate(drive,area,point,stowed)
    pose=drive.pose()
    dx,dy=bottle[0]-pose[0],bottle[1]-pose[1]
    angle=math.atan2(dy,dx)-math.asin(max(-.95,min(.95,local_goal['y']/math.hypot(dx,dy))))
    face(drive,area,angle,stowed)
    measured=sight(drive,observer,12.,bottle)
    if not measured:
        raise RuntimeError('对准后未复核原来的瓶子，保持停车')
    _,target=measured
    if same_target(target,local_goal):
        stationary_bottle(drive,target)
        return
    predicted=local_to_world(drive.pose(),(target['x']-local_goal['x'],0.))
    if not drive.plan(area).segment_safe(drive.pose(),predicted):
        raise RuntimeError('抓取停车点缺少地图余量')

    def check():
        stowed()
        if not drive.plan(area).segment_safe(drive.pose(),predicted):
            raise RuntimeError('近距离路线已变化')

    start=drive.odom[:2]
    if drive.travel+target['x']-local_goal['x']>8.:
        raise RuntimeError('本轮接近会超出累计行程限制')
    drive.motion_guard=check
    try:
        observer.accept_depth=None
        finish_approach(drive,observer,target,local_goal['x'],local_goal['y'])
    finally:
        drive.motion_guard=None
        drive.travel+=math.dist(start,drive.odom[:2])
    measured=sight(drive,observer,12.,bottle)
    if not measured or not same_target(measured[1],local_goal):
        raise RuntimeError('已停稳，但同一瓶子未通过本车示教位置的近距深度核对')
    stationary_bottle(drive,measured[1])


def sample_at_start(drive,arm,route):
    drive.verify_stopped()
    arm.sample(route[0])
    if sum(math.hypot(x,y)<.32 for x,y in drive.points()):
        raise RuntimeError('车周存在过近的障碍，保持停车')


def carry_and_drop(drive,parked,arm,route,motors,contact,area,drop,release,trial,event=ignore_event):
    event('fold_with_bottle')
    arm.traverse(parked,route[::-1],motors[::-1],contact)
    if trial and not confirm(arm.bus,parked,'确认瓶子收拢后不拖地、不遮挡、不碰车，输入 CARRY：','CARRY',contact):
        raise RuntimeError('尚未现场确认带瓶收拢姿态')

    def held():
        arm.sample(route[0],contact)

    pose=drive.plan(area).drop_point(drive.pose(),drop,release)
    emit('【持瓶前往投放区】',parking=pose)
    event('carry_to_drop',observer_confirmed_fold=trial)
    navigate(drive,area,pose[:2],held)
    face(drive,area,pose[2],held)
    parked.odom=drive.odom
    parked.node_guard.ready()
    event('arrived_at_drop')

    def drop_clear():
        pose=drive.pose()
        if not drive.plan(area).drop_safe(pose,drop,release):
            raise RuntimeError('投放位置或落点已超出当前安全区域')
        points=drive.points()
        if sum(x>0 and abs(y)<x for x,y in points)<20 or any(.18<x<release[0]+.15 and abs(y-release[1])<.18 for x,y in points):
            raise RuntimeError('投放口附近出现障碍或雷达覆盖不足')

    drop_clear()
    arm.traverse(parked,route,motors,contact)
    drop_clear()
    if trial and not confirm(arm.bus,parked,'确认夹爪在投放区正上方，输入 RELEASE：','RELEASE',contact):
        raise RuntimeError('尚未现场确认放爪位置')
    drop_clear()
    arm.release(parked,route[-1],contact)
    event('gripper_opened')
    arm.traverse(parked,route[::-1],motors[::-1])
    event('empty_arm_folded')
    emit('【投放动作完成】夹爪已打开并收回')


def handle_bottle(drive,arm,observer,area,drop,route,motors,release,trial,expected,event=ignore_event):
    def stowed():
        arm.sample(route[0])

    def pickup_candidate(seen):
        return seen and inside(area,seen[0],.12) and not inside(drop,seen[0],-.16)

    visited=[drive.pose()[:2]]
    for _ in range(12):
        angle=drive.pose()[2]
        for offset in (0.,.67,-.67):
            if offset:
                face(drive,area,angle+offset,stowed)
            seen=sight(drive,observer,5.)
            if pickup_candidate(seen):
                break
        if pickup_candidate(seen):
            break
        point=drive.plan(area).patrol_point(drive.pose(),visited)
        if not point:
            return False
        emit('【巡航观察点】',point=point)
        navigate(drive,area,point,stowed)
        visited.append(drive.pose()[:2])
    else:
        return False
    bottle,_=seen
    emit('【已锁定瓶子】',map_xy=bottle)
    event('bottle_locked')
    line_up(drive,observer,area,bottle,arm.pick['target'],stowed)
    event('aligned_and_stopped')
    parked=Parked(drive)
    try:
        parked.node_guard.ready()
        if trial and not confirm(arm.bus,parked,'确认底盘停稳且伸臂范围清空，输入 REACH：','REACH'):
            raise RuntimeError('尚未现场确认伸臂范围')
        arm.traverse(parked,route,motors)
        event('grasp_path_started')
        contact=motion(arm.bus,parked,arm.pick_path,arm.pick_moves,arm.opening,arm.closed,
                       arm.direction,arm.pick['target'],trial=trial,event=event)
        if trial and not confirm(arm.bus,parked,'确认实际离地且夹稳，输入 LIFTED：','LIFTED',contact):
            raise RuntimeError('尚未确认瓶底离地')
        event('raised_with_grip_feedback',observer_confirmed_lift=trial)
        carry_and_drop(drive,parked,arm,route,motors,contact,area,drop,release,trial,event)
        if trial and confirm(arm.bus,parked,'现场确认瓶子落在投放区且不随空爪移动，输入 DELIVERED：','DELIVERED'):
            save_record(APPROVAL,expected)
            emit('【本车验收已记录】可运行 MissionRun')
            event('delivery_observer_confirmed')
        elif trial:
            raise RuntimeError('实际落点尚未确认，未记录整套验收')
    finally:
        parked.node.destroy_node()
    return True


def cycle(drive,arm,args,event=ignore_event):
    event('check_zones_and_arm')
    cfg=json.loads(ZONES.read_bytes())
    if cfg['map_source']!=drive.map_source:
        raise RuntimeError('区域属于其他建图会话，请重新运行 MissionZones')
    area,drop=rectangle(cfg['area']),rectangle(cfg['drop'])
    if not all(inside(area,p) for p in (drop[:2],drop[2:])):
        raise RuntimeError('投放区必须在巡航范围内')
    route,motors,release=arm.load_route()
    expected=arm.binding_record()
    if args.mode=='run' and (not APPROVAL.is_file() or json.loads(APPROVAL.read_bytes())!=expected):
        raise RuntimeError('本车任务路径尚未通过 MissionTrial')
    if not .275<=arm.pick['target']['x']<=.325 or abs(arm.pick['target']['y'])>.075:
        raise RuntimeError('本车抓取示教点不在自动靠近范围：前向 0.275–0.325 米、横向不超过 0.075 米')
    sample_at_start(drive,arm,route)
    pose=drive.pose()
    drive.plan(area).drop_point(pose,drop,release)
    observer=BottleObserver(drive.n,drive.tf,depth_only=True)
    vision_ready(drive,observer)
    emit('【任务前置检查通过】',map_source=drive.map_source,area=area,drop=drop)
    event('readiness_passed')
    if args.mode=='check':
        return
    drive.origin,drive.odom_origin=pose[:2],drive.odom[:2]
    drive.deadline=time.monotonic()+480
    drive.start_publishing()
    trial=args.mode=='trial'
    completed=0
    for _ in range(1 if trial else 3):
        event('searching',cycle=completed+1)
        if not handle_bottle(drive,arm,observer,area,drop,route,motors,release,trial,expected,event):
            emit('【巡航结束】可达观察点未确认到新的瓶子')
            event('no_new_bottle')
            break
        completed+=1
        if not trial and completed<3:
            arm.sample(route[0])
            drive.verify_stopped()
            emit('【继续巡航】空爪已收拢，排除投放区内的瓶子')
            event('patrol_resumed')
    drive.stop()
    event('saving_map',release_cycles=completed,travel_m=round(drive.travel,3))
    result=subprocess.run(['bash','save_map.sh'],cwd=ROOT,check=False,timeout=25)
    summary=dict(release_cycles=completed,travel_m=round(drive.travel,3),map_saved=result.returncode==0)
    emit('【任务结束】',**summary)
    event('mission_summary',**summary)
    if trial and completed==0:
        raise RuntimeError('本轮没有发现并成功投放瓶子，未完成首次验收')


def main(mode,event=ignore_event):
    verify_identity()
    with (ROOT/'keyboard.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        drive=MissionDrive()
        arm=None
        try:
            event('check_base_and_live_map')
            drive.prepare(False)
            pose=drive.ready_map()
            if mode=='zones':
                zones(drive,pose)
            else:
                arm=MissionArm()
                if mode=='teach':
                    parked=Parked(drive)
                    try:
                        parked.node_guard.ready()
                        arm.teach(parked)
                    finally:
                        parked.node.destroy_node()
                else:
                    cycle(drive,arm,argparse.Namespace(mode=mode),event)
        finally:
            drive.stop()
            if arm:
                arm.close()
            drive.n.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('mode',choices=('zones','teach','check','trial','run'))
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    mode=ap.parse_args().mode
    report=MissionReport(ROOT/'reports',mode) if mode in ('trial','run') else None
    try:
        main(mode,report.mark if report else ignore_event)
    except KeyboardInterrupt:
        if report:
            report.finish('interrupted','操作员发出停止信号或连接关闭')
        emit('【停止】底盘停车，机械臂保留当前位置')
        raise SystemExit(130)
    except (RuntimeError,OSError,ValueError,KeyError,TypeError,EOFError,subprocess.SubprocessError) as error:
        if report:
            report.finish('stopped',str(error))
        emit('【停止】',reason=str(error))
        raise SystemExit(2)
    else:
        if report:
            report.finish('finished')
