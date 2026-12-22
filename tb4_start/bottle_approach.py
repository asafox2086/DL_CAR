#!/usr/bin/env python3
"""Move a stowed TurtleBot4 to a camera-confirmed standoff from one bottle."""
import argparse
import fcntl
import json
import math
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from auto_survey import GuardedDrive, ROOT, MARGIN, corridor_clear, stop, verify_identity, wrap
from bottle_localize import BottleObserver


STANDOFF = .58
MAX_TRAVEL = 1.30
PICK_X = .292
PICK_Y = .025


class BottleEchoLost(RuntimeError):
    pass


def observe(drive, observer, since=0):
    end = time.monotonic() + 9
    while time.monotonic() < end:
        drive.pump()
        result = observer.confirmed(since,require_depth=observer.depth_only,
                                    tolerance=.018 if observer.depth_only else .035)
        if result:
            return result
        time.sleep(.03)
    raise RuntimeError(observer.problem or f'未收到三帧一致的定位，最近观测：{list(observer.result)[-4:]}')


def track_bottle(drive, x, y, travelled):
    points = drive.points()
    if sum(px > 0 and abs(py) < px for px, py in points) < 20:
        raise RuntimeError('车前雷达覆盖不足，已停车')
    predicted = x-travelled
    matched = [p for p in points if abs(p[0]-predicted) < .057 and abs(p[1]-y) < .057]
    if len(matched) < 3:
        raise BottleEchoLost('目标回波不足，已停车')
    if min(px for px,_ in matched) < .244:
        raise RuntimeError('雷达测得距目标过近，已停车')
    centre_x = sorted(px for px,_ in matched)[len(matched)//2]
    centre_y = sorted(py for _,py in matched)[len(matched)//2]
    return points, set(matched), centre_x, centre_y


def finish_approach(drive, observer, target, pick_x=PICK_X, pick_y=PICK_Y):
    x,y = target['x'],target['y']
    if not .32 <= x <= .70 or abs(y-pick_y) > .045 or not .275<=pick_x<=.325 or x-pick_x<.012:
        raise RuntimeError('瓶子不在已核验的最终接近走廊')
    limit = x-pick_x
    start = drive.odom
    c,s = math.cos(start[2]),math.sin(start[2])
    deadline = time.monotonic() + limit/.035 + 5
    try:
        while time.monotonic() < deadline:
            drive.pump()
            issue = drive.readiness()
            if issue:
                raise RuntimeError(issue)
            ax,ay,yaw = drive.odom
            travelled = (ax-start[0])*c + (ay-start[1])*s
            drift = -(ax-start[0])*s + (ay-start[1])*c
            if abs(wrap(yaw-start[2])) > .10 or abs(drift) > .045:
                raise RuntimeError('最后靠近时底盘偏离正前方')
            try:
                points, bottle, centre_x, _ = track_bottle(drive,x,y,travelled)
            except BottleEchoLost:
                print('【停车】瓶子在近处缺少雷达回波，停车后改用深度确认最终位置。', flush=True)
                break
            if centre_x <= pick_x+.008 or travelled >= limit:
                break
            remaining = min(limit-travelled, centre_x-pick_x)
            nearby=[(px,py) for px,py in points
                    if 0 < px < remaining+MARGIN and abs(py) < MARGIN and (px,py) not in bottle]
            if nearby:
                closest=sorted(nearby,key=lambda p:math.hypot(*p))[:4]
                raise RuntimeError('瓶子旁边出现其他障碍，已停车。非瓶子雷达点（车体米）：'+
                                   str([(round(px,3),round(py,3)) for px,py in closest]))
            drive.velocity(linear=.045)
            time.sleep(.04)
        else:
            raise RuntimeError('最后靠近超时')
    finally:
        drive.stop()
    drive.verify_stopped()
    dx,dy = drive.odom[0]-start[0],drive.odom[1]-start[1]
    travelled = dx*c+dy*s
    try:
        _,_,final_x,final_y = track_bottle(drive,x,y,travelled)
    except BottleEchoLost:
        observer.require_floor_lidar = False
        observer.depth_only = True
        since = drive.n.get_clock().now().nanoseconds
        result = observe(drive,observer,since)
        if result['method'] != 'aligned_depth':
            raise RuntimeError('未能用瓶身深度确认最终位置')
        final_x, final_y = result['x'],result['y']
    print(f'【完成最后靠近】里程 {travelled:.3f} 米，最终距离 x={final_x:.3f}, y={final_y:.3f}',flush=True)
    if not max(.257,pick_x-.025) < final_x < pick_x+.038 or abs(final_y-pick_y) > .045:
        raise RuntimeError('已停车，瓶身未到已记录的抓取位置')


def run(apply, finish):
    verify_identity()
    with (ROOT/'keyboard.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        drive = GuardedDrive()
        observer = BottleObserver(drive.n,drive.tf,depth_only=finish)
        try:
            # The approach consumes the live hazard stream without reconfiguring
            # the base. prepare still checks the stop timeout and fresh telemetry.
            drive.prepare(False)
            drive.verify_stopped()
            start = drive.odom[:2]
            before = observe(drive,observer)
            print('【定位】' + json.dumps(before), flush=True)
            if not apply:
                print('【通过】仅检查瓶子位置，未移动底盘', flush=True)
                return
            drive.start_publishing()
            if finish:
                finish_approach(drive,observer,before)
                return
            travelled = 0.
            estimate = before
            for _ in range(14):
                x, y = estimate['x'], estimate['y']
                bearing = math.atan2(y,x)
                if abs(bearing) > .38:
                    raise RuntimeError('瓶子偏离正前方的试验走廊')
                if x < .46:
                    raise RuntimeError('当前已过接近停止位置，保持停车')
                if .32 <= x <= STANDOFF+.035 and abs(y-PICK_Y) <= .045:
                    print(f'【接近】远处阶段完成，累计 {travelled:.3f} 米，进入最后对准。', flush=True)
                    finish_approach(drive,observer,estimate)
                    return
                distance = max(0., min(.18, x-STANDOFF,MAX_TRAVEL-travelled))
                angle = 0. if abs(bearing) <= .07 else max(-.23,min(.23,bearing))
                if distance < .035:
                    distance = 0.
                if not distance and not angle:
                    raise RuntimeError('接近距离达到限制，未确认目标在停止范围')
                if not corridor_clear(drive.points(),angle,distance):
                    raise RuntimeError('雷达未证实完整前进通道')
                moved = drive.segment(angle,distance,start,start,MAX_TRAVEL+.14)
                drive.verify_stopped()
                travelled += moved
                after_stop = drive.n.get_clock().now().nanoseconds
                estimate = observe(drive,observer,after_stop)
                print(f'【接近】本段 {moved:.3f} 米。停车后重新定位 {json.dumps(estimate)}',flush=True)
            raise RuntimeError('接近分段上限已达到')
        finally:
            drive.stop()
            drive.n.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--finish', action='store_true', help='Run the calibrated last straight segment')
    args = parser.parse_args()
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    try:
        run(args.apply,args.finish)
    except KeyboardInterrupt:
        print('【结束】已请求停车', flush=True)
        raise SystemExit(130)
    except (RuntimeError,OSError,ValueError) as exc:
        print(f'【停止】{exc}', flush=True)
        raise SystemExit(2)
