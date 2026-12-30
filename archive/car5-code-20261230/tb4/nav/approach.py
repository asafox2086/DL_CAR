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

from tb4.nav.explore import GuardedDrive, ROOT, MARGIN, corridor_clear, stop, verify_identity, wrap
from tb4.perception.bottle import BottleObserver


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
    return None


def track_bottle(drive, x, y, travelled):
    points = drive.points()
    predicted = x-travelled
    matched = [p for p in points if abs(p[0]-predicted) < .057 and abs(p[1]-y) < .057]
    if not matched:
        return points, set(), max(0.0, predicted), y
    centre_x = sorted(px for px,_ in matched)[len(matched)//2]
    centre_y = sorted(py for _,py in matched)[len(matched)//2]
    return points, set(matched), centre_x, centre_y


def finish_approach(drive, observer, target, pick_x=PICK_X, pick_y=PICK_Y):
    x,y = target['x'],target['y']
    limit = max(0., x-pick_x)
    start = drive.odom
    c,s = math.cos(start[2]),math.sin(start[2])
    deadline = time.monotonic() + limit/.035 + 5
    try:
        while time.monotonic() < deadline:
            drive.pump()
            issue = drive.readiness()
            ax,ay,yaw = drive.odom
            travelled = (ax-start[0])*c + (ay-start[1])*s
            drift = -(ax-start[0])*s + (ay-start[1])*c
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
            drive.velocity(linear=.045)
            time.sleep(.04)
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
        final_x, final_y = (result['x'], result['y']) if result else (x, y)
    print(f'【完成最后靠近】里程 {travelled:.3f} 米，最终距离 x={final_x:.3f}, y={final_y:.3f}',flush=True)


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
            if before is None:
                print('【停止】未取得瓶子定位', flush=True)
                return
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
                if .32 <= x <= STANDOFF+.035 and abs(y-PICK_Y) <= .045:
                    print(f'【接近】远处阶段完成，累计 {travelled:.3f} 米，进入最后对准。', flush=True)
                    finish_approach(drive,observer,estimate)
                    return
                distance = max(0., min(.18, x-STANDOFF,MAX_TRAVEL-travelled))
                angle = 0. if abs(bearing) <= .07 else max(-.23,min(.23,bearing))
                if distance < .035:
                    distance = 0.
                moved = drive.segment(angle,distance,start,start,MAX_TRAVEL+.14)
                drive.verify_stopped()
                travelled += moved
                after_stop = drive.n.get_clock().now().nanoseconds
                estimate = observe(drive,observer,after_stop)
                print(f'【接近】本段 {moved:.3f} 米。停车后重新定位 {json.dumps(estimate)}',flush=True)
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
