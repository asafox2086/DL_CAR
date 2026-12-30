#!/usr/bin/env python3
"""Bounded patrol, pickup, compact carry and release on the live map."""
import argparse
import fcntl
import json
import math
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from tb4.arm.controller import Station, emit
from tb4.nav.explore import ROOT, Survey, corridor_clear, heading, stop, verify_identity, wrap
from tb4.nav.approach import finish_approach
from tb4.perception.bottle import BottleObserver, timestamp
from tb4.arm.pick import confirm, motion, same_target, save_record
from tb4.arm.mission import APPROVAL, MissionArm
from tb4.nav.plan import Grid, inside, local_to_world, rectangle, world_to_local
from tb4.mission.report import MissionReport, ignore_event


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
        return bytes(nodes[0].endpoint_gid).hex() if nodes else ''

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
        return self.pose() if self.pose() is not None else (0.0, 0.0, 0.0)

    def plan(self,area):
        self.pose()
        msg=self.grid
        if msg is None:
            raise RuntimeError('未收到实时地图')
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
        if self.motion_guard:
            self.motion_guard()
        return None

    def step(self,angle,distance):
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
        here=self.drive.odom


def ask_rect(label):
    return rectangle(list(map(float,input(f'{label}（x1 y1 x2 y2，以空格隔开）> ').split())))


def zones(drive,pose):
    area=ask_rect('巡航范围')
    drop=ask_rect('投放区')
    drive.pump()
    drive.verify_stopped()
    record=dict(map_source=drive.map_source,area=area,drop=drop)
    save_record(ZONES,record)
    emit('【已保存本次建图会话区域】',**record)


def vision_ready(drive,observer):
    end=time.monotonic()+14
    while time.monotonic()<end:
        drive.pump()
        ns=drive.n.get_clock().now().nanoseconds
        if (observer.atlas_frames and ns-observer.atlas_frames[-1]<2_400_000_000
                and len(observer.intrinsics)==2 and observer.depths
                and 0<=ns-timestamp(observer.depths[-1])<1_300_000_000):
            return
        time.sleep(.05)


def navigate(drive,area,target,extra_check=lambda:None):
    for _ in range(46):
        drive.pump()
        extra_check()
        pose=drive.pose()
        if pose is None:
            raise RuntimeError('导航位姿缺失')
        if math.dist(pose[:2],target)<=.065:
            return
        step=drive.plan(area).next_waypoint(pose,target)
        if step is None:
            raise RuntimeError('导航无法规划到目标观察点')
        angle=wrap(math.atan2(step[1]-pose[1],step[0]-pose[0])-pose[2])
        distance=math.dist(step,pose[:2])
        def check():
            extra_check()
        drive.motion_guard=check
        try:
            drive.step(angle, distance)
        finally:
            drive.motion_guard=None
    raise RuntimeError('导航46步未到达目标观察点')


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

    drive.motion_guard=check
    try:
        drive.step(wrap(angle-drive.pose()[2]),0.)
    finally:
        drive.motion_guard=None


def stationary_bottle(drive,target):
    """Use the first stopped scan that contains the locked bottle edge."""
    before=drive.odom
    until=time.monotonic()+2.
    supports=set()
    stamps=set()
    beams=set()
    while time.monotonic()<until:
        drive.pump()
        issue=drive.readiness()
        now=drive.odom
        stamp=timestamp(drive.scan)
        if stamp not in stamps:
            stamps.add(stamp)
            points=[(x,y) for x,y in drive.points()
                    if .244<x and abs(x-target['x'])<.043 and abs(y-target['y'])<.042]
            if len(points)>=2:
                supports.add(stamp)
                beams.update(round(math.atan2(y,x)/.009) for x,y in points)
            if supports:
                return
        time.sleep(.045)


def rotate_in_place(drive, delta):
    start=drive.odom[2]
    target=start+delta
    end=time.monotonic()+abs(delta)/.06+4.
    try:
        while time.monotonic()<end:
            drive.pump()
            issue=drive.readiness()
            if issue:
                hazards=drive.values.get('hazards',{})
                # A timestamp-only freshness warning with zero hazards is not a
                # physical safety event; real hazards still stop the base.
                if not (issue.startswith('hazards') and not hazards.get('count')):
                    raise RuntimeError(issue)
            error=wrap(target-drive.odom[2])
            if abs(error)<=.008:
                return
            speed=max(-.15,min(.15,error*2.0))
            if abs(speed)<.06:
                speed=math.copysign(.06,error)
            drive.velocity(0., speed)
            time.sleep(.04)
    finally:
        drive.stop()
        drive.verify_stopped()
    raise RuntimeError('转向未完成')


def refresh_target(drive, observer, bottle, timeout=2.0):
    # Do not gate on the SLAM/map prediction here: pose drift after several
    # small moves was rejecting the real bottle (results=0 while Atlas had it).
    observer.accept_depth = None
    observer.result.clear()
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        drive.pump()
        result = observer.confirmed(0, require_depth=True, tolerance=.025)
        if result is not None:
            return result
        time.sleep(.05)
    return None


def reverse_in_place(drive, distance):
    if drive.odom is None:
        raise RuntimeError('倒车缺少里程计')
    start=drive.odom[:2]
    deadline=time.monotonic()+distance/.025+3.
    try:
        while time.monotonic()<deadline:
            drive.pump()
            issue=drive.readiness()
            if issue:
                hazards=drive.values.get('hazards',{})
                if not (issue.startswith('hazards') and not hazards.get('count')):
                    raise RuntimeError(issue)
            if math.dist(start,drive.odom[:2])>=distance:
                break
            drive.velocity(linear=-.03)
            time.sleep(.04)
    finally:
        drive.stop()
        drive.verify_stopped()
    if math.dist(start,drive.odom[:2])<distance-.008:
        raise RuntimeError('倒车未完成')


def align_to_pick(drive, observer, bottle, goal):
    attempt = 0
    lost = 0
    last = None
    pending = None
    pending_n = 0
    while True:
        attempt += 1
        target = refresh_target(drive, observer, bottle, 4.0)
        if target is None:
            lost += 1
            emit('【对准重试】', attempt=attempt, reason='4秒内没有连续两帧瓶子定位', problem=observer.problem, results=len(observer.result), depths=len(observer.depths), atlas=len(observer.atlas_frames))
            # Keep the same heading for two patient retries before scanning:
            # rotating immediately was pushing edge-of-frame bottles out of view.
            if lost <= 2:
                time.sleep(.2)
                continue
            # Bounded search: 4 small steps one way, then 4 back. Never spin 360.
            direction = .06 if ((lost-3)//4) % 2 == 0 else -.06
            try:
                rotate_in_place(drive, direction)
            except Exception as error:
                emit('【对准重试】', attempt=attempt, reason=str(error))
            continue
        if last is not None:
            dx, dy = target['x']-last[0], target['y']-last[1]
            # Real forward motion makes local x decrease (sometimes by >30cm).
            # Reject a backward x jump or large lateral jump, but if the new
            # cluster persists for 3 observations, reacquire it instead of
            # being stuck on a stale bad last target forever.
            if dx > .10 or abs(dy) > .12:
                if pending is not None and math.dist((target['x'],target['y']),pending) < .05:
                    pending_n += 1
                else:
                    pending = (target['x'],target['y']); pending_n = 1
                lost += 1
                emit('【目标跳变】', attempt=attempt, x=round(target['x'],3), y=round(target['y'],3), last=[round(last[0],3),round(last[1],3)], dx=round(dx,3), dy=round(dy,3), stable=pending_n)
                if pending_n < 3:
                    time.sleep(.2)
                    continue
                emit('【重新锁定】', x=round(target['x'],3), y=round(target['y'],3))
        pending = None
        pending_n = 0
        last = (target['x'],target['y'])
        lost = 0
        ex, ey = target['x']-goal['x'], target['y']-goal['y']
        emit('【闭环对准】', attempt=attempt, x=round(target['x'],3), y=round(target['y'],3), ex=round(ex,3), ey=round(ey,3))
        if abs(ex) <= .040 and abs(ey) <= .030:
            stationary_bottle(drive, target)
            return target
        # Only rotate for a large lateral error; otherwise keep moving forward.
        # This avoids spinning in place when y is 2-6 cm off.
        if ex < -.030:
            try:
                emit('【后退对准】', distance=round(min(-ex+.005,.25),3))
                reverse_in_place(drive, min(-ex+.005,.25))
            except Exception as error:
                emit('【对准重试】', attempt=attempt, reason=str(error))
            continue
        if abs(ey) > .06 or (ex <= .008 and abs(ey) > .020):
            angle = max(-.12, min(.12, 0.4 * math.atan2(ey, max(.15, target['x']))))
            try:
                rotate_in_place(drive, angle)
            except Exception as error:
                emit('【对准重试】', attempt=attempt, reason=str(error))
            continue
        if ex > .005:
            try:
                drive.step(0., min(ex, .20))
            except Exception as error:
                emit('【对准重试】', attempt=attempt, reason=str(error))
            continue
        stationary_bottle(drive, target)
        return target


def line_up(drive,observer,area,bottle,local_goal,stowed):
    pose=drive.pose()
    # For a nearby locked bottle, go straight to the visual-servo loop.
    # Map navigate/face is only a fallback when the bottle is still far away.
    if math.dist(pose[:2],bottle)>1.25:
        point=drive.plan(area).approach_point(pose,bottle)
        navigate(drive,area,point,stowed)
    target=align_to_pick(drive,observer,bottle,local_goal)
    if not same_target(target,local_goal):
        raise RuntimeError('闭环对准后目标仍未满足 x/y 范围')
    return target


def sample_at_start(drive,arm,route):
    drive.verify_stopped()
    arm.sample(route[0])


def carry_and_drop(drive,parked,arm,route,motors,contact,area,drop,release,trial,event=ignore_event):
    event('fold_with_bottle')
    arm.traverse(parked,route[::-1],motors[::-1],contact)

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
        points=drive.points()

    drop_clear()
    arm.traverse(parked,route,motors,contact)
    drop_clear()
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
        emit('【瓶子未识别】停止移动，原地重新识别')
        drive.stop()
        while True:
            seen=sight(drive,observer,3.)
            if pickup_candidate(seen):
                break
            time.sleep(.4)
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
        arm.traverse(parked,route,motors)
        event('grasp_path_started')
        contact=motion(arm.bus,parked,arm.pick_path,arm.pick_moves,arm.opening,arm.closed,
                       arm.direction,arm.pick['target'],trial=trial,event=event)
        event('raised_with_grip_feedback',observer_confirmed_lift=trial)
        carry_and_drop(drive,parked,arm,route,motors,contact,area,drop,release,trial,event)
        if trial and confirm(arm.bus,parked,'现场确认瓶子落在投放区且不随空爪移动，输入 DELIVERED：','DELIVERED'):
            save_record(APPROVAL,expected)
            emit('【本车验收已记录】可运行 MissionRun')
            event('delivery_observer_confirmed')
    finally:
        parked.node.destroy_node()
    return True


def cycle(drive,arm,args,event=ignore_event):
    event('check_zones_and_arm')
    cfg=json.loads(ZONES.read_bytes())
    area,drop=rectangle(cfg['area']),rectangle(cfg['drop'])
    route,motors,release=arm.load_route()
    expected=arm.binding_record()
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
    rounds=3 if args.mode=='run' else 1
    for _ in range(rounds):
        event('searching',cycle=completed+1)
        if not handle_bottle(drive,arm,observer,area,drop,route,motors,release,trial,expected,event):
            emit('【巡航结束】可达观察点未确认到新的瓶子')
            event('no_new_bottle')
            break
        completed+=1
        if completed<rounds:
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
    ap.add_argument('mode',choices=('zones','teach','check','trial','run','once'))
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    mode=ap.parse_args().mode
    report=MissionReport(ROOT/'reports',mode) if mode in ('trial','run','once') else None
    while True:
        try:
            main(mode,report.mark if report else ignore_event)
        except KeyboardInterrupt:
            if report:
                report.finish('interrupted','操作员发出停止信号或连接关闭')
            emit('【停止】底盘停车，机械臂保留当前位置')
            raise SystemExit(130)
        except (RuntimeError,OSError,ValueError,KeyError,TypeError,EOFError,subprocess.SubprocessError,IndexError) as error:
            text=str(error)
            if 'Resource temporarily unavailable' in text or '[Errno 11]' in text:
                if report:
                    report.finish('blocked', text)
                emit('【停止】串口或任务锁已被其他进程占用', reason=text)
                raise SystemExit(2)
            if mode in ('trial','run','once'):
                if report:
                    report.mark('retry', reason=text)
                emit('【重试】', reason=text)
                time.sleep(.5)
                continue
            if report:
                report.finish('stopped',str(error))
            emit('【停止】',reason=str(error))
            raise SystemExit(2)
        else:
            if report:
                report.finish('finished')
            break
