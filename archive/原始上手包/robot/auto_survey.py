#!/usr/bin/env python3
"""Bounded, forward-only local exploration using live SLAM and the vehicle's safety data."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions

from keyboard import NativeProbe
from native_keyboard_policy import backup_limit_only, obstacle_problem


ROOT = Path(__file__).resolve().parent
MARGIN = .32


def heading(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def corridor_clear(points, angle, distance):
    c, s = math.cos(angle), math.sin(angle)
    forward = [(c*x + s*y, -s*x + c*y) for x, y in points]
    coverage = sum(x > 0 and abs(y) < x for x, y in forward)
    return coverage >= 20 and not any(
        0 < x < distance + MARGIN and abs(y) < MARGIN for x, y in forward
    )


def goal(grid, pose, start, points, visits, radius, turn_limit, metres):
    x, y, yaw = pose
    origin = grid.info.origin
    scale = grid.info.resolution
    rotation = heading(origin.orientation)
    c, s = math.cos(rotation), math.sin(rotation)
    cells = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)
    sample_radius = math.ceil(MARGIN/scale)
    iy, ix = np.ogrid[-sample_radius:sample_radius+1, -sample_radius:sample_radius+1]
    disk = (ix*scale)**2 + (iy*scale)**2 <= MARGIN**2

    def grid_point(px, py):
        dx, dy = px-origin.position.x, py-origin.position.y
        return math.floor((c*dy-s*dx)/scale), math.floor((c*dx+s*dy)/scale)

    options = []
    for deg in [0, 20, -20, 40, -40, 65, -65, 90, -90, 135, -135, 180]:
        if abs(deg) > turn_limit:
            continue
        if deg and (len(points) < 90 or any(math.hypot(*point) < MARGIN for point in points)):
            continue
        angle = math.radians(deg)
        for distance in (min(.24, metres), min(.13, metres)):
            end = (x + distance*math.cos(yaw+angle), y + distance*math.sin(yaw+angle))
            if math.dist(start, end) > radius-.05 or not corridor_clear(points, angle, distance):
                continue
            blocked = False
            for t in (.35, .65, 1):
                row, col = grid_point(x + t*(end[0]-x), y + t*(end[1]-y))
                lo, hi = row-sample_radius, row+sample_radius+1
                left, right = col-sample_radius, col+sample_radius+1
                if lo < 0 or left < 0 or hi > cells.shape[0] or right > cells.shape[1]:
                    blocked = True
                    break
                if np.any(cells[lo:hi,left:right][disk] >= 45) or not 0 <= cells[row, col] < 45:
                    blocked = True
                    break
            if blocked:
                continue
            row, col = grid_point(*end)
            size = math.ceil(.65/scale)
            local = cells[max(0,row-size):row+size+1, max(0,col-size):col+size+1]
            unknown = float(np.mean(local < 0))
            novelty = min(math.dist(end, previous) for previous in visits)
            if novelty < .105:
                continue
            options.append((novelty + .35*unknown - .003*abs(deg), angle, distance))
    return max(options)[1:] if options else None


class GuardedDrive(NativeProbe):
    def __init__(self):
        self.odom = None
        super().__init__()
        self.publisher = None

    def callback(self, name, msg):
        super().callback(name, msg)
        if name == 'odom':
            p = msg.pose.pose
            self.odom = p.position.x, p.position.y, heading(p.orientation)

    def pose(self):
        if self.odom is None:
            raise RuntimeError('等待新里程计')
        return self.odom

    def pump(self):
        for _ in range(36):
            rclpy.spin_once(self.n, timeout_sec=0)

    def velocity(self, linear=0., angular=0.):
        if self.publisher:
            msg = Twist()
            msg.linear.x = linear
            msg.angular.z = angular
            self.publisher.publish(msg)

    def prepare(self, apply):
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            rclpy.spin_once(self.n, timeout_sec=.08)
        try:
            settings = self.parameters('motion_control', ['safety_override','wheels_stop_threshold_sec'])
        except RuntimeError:
            settings = self.parameters('motion_control', ['safety_override','wheels_stop_threshold_sec'])
        if settings['safety_override'] != 'none' or not 0 < (settings['wheels_stop_threshold_sec'] or 0) <= .5:
            raise RuntimeError('底盘保护或速度超时设置未通过')
        if apply:
            self.configure_periodic_hazards()
        if not self.preflight(18):
            raise RuntimeError('底盘前置检查未通过')

    def start_publishing(self):
        if not any(e.node_name == 'motion_control' for e in self.n.get_subscriptions_info_by_topic('/cmd_vel')):
            raise RuntimeError('底盘速度订阅未连接')
        self.publisher = self.n.create_publisher(Twist, '/cmd_vel', 10)

    def stop(self):
        if self.publisher:
            for _ in range(12):
                self.velocity()
                self.pump()
                time.sleep(.035)

    def verify_stopped(self):
        end = time.monotonic() + 2
        steady_since = None
        while time.monotonic() < end:
            self.pump()
            odom = self.values.get('odom', {})
            now = time.monotonic()
            if (self.fresh.problem('odom', now, .7) is None
                    and abs(odom.get('linear', 1)) < .014 and abs(odom.get('angular', 1)) < .04):
                steady_since = steady_since or now
                if now-steady_since >= .22:
                    return
            else:
                steady_since = None
            time.sleep(.035)
        raise RuntimeError('未能用新里程计确认底盘已停车')

    def segment(self, angle, distance, start, home, radius):
        before = self.odom
        travel = 0.
        deadline = time.monotonic() + abs(angle)/.10 + distance/.035 + 4
        alignment = before[2] + angle
        hazard_wait = None
        try:
            while time.monotonic() < deadline:
                self.pump()
                issue = self.readiness()
                hazards = self.values.get('hazards', {})
                if (issue and issue.startswith('hazards') and hazards
                        and (not hazards.get('count') or backup_limit_only(hazards))):
                    self.velocity()
                    hazard_wait = hazard_wait or time.monotonic()
                    if time.monotonic() - hazard_wait < 1.25:
                        time.sleep(.035)
                        continue
                if issue:
                    raise RuntimeError(issue)
                hazard_wait = None
                pose = self.pose()
                if math.dist(pose[:2], start) >= radius or math.dist(self.odom[:2], home) >= radius:
                    raise RuntimeError('接近本轮活动范围边界')
                error = wrap(alignment-self.odom[2])
                points = self.points()
                if abs(error) > .06 and travel <= .015:
                    angular = max(-.18, min(.18, error))
                    issue = obstacle_problem(points, 0., angular, radius=.22)
                    if issue:
                        raise RuntimeError(issue)
                    self.velocity(angular=angular)
                else:
                    travel = math.dist(before[:2], self.odom[:2])
                    if travel >= distance:
                        return travel
                    if abs(error) > .15 or not corridor_clear(points, 0., distance-travel):
                        raise RuntimeError('前进通道或车头方向发生变化')
                    self.velocity(linear=.055)
                time.sleep(.035)
            raise RuntimeError('运动超时，已发停车')
        finally:
            self.stop()


class Survey(GuardedDrive):
    def __init__(self):
        super().__init__()
        self.grid = None
        self.n.create_subscription(
            OccupancyGrid, '/map', self.map_received,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def map_received(self, msg):
        if 0 < msg.info.width * msg.info.height <= 2_000_000 and .015 <= msg.info.resolution <= .15:
            self.grid = msg

    def age(self, stamp):
        return (self.n.get_clock().now().nanoseconds - stamp.sec*1_000_000_000 - stamp.nanosec)/1e9

    def pose(self):
        super().pose()
        if self.grid is None:
            raise RuntimeError('等待实时地图')
        if not -.3 < self.age(self.grid.header.stamp) < 2.5:
            raise RuntimeError('实时地图已过期')
        try:
            tf = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except tf2_ros.TransformException as exc:
            raise RuntimeError('地图到车身的坐标未连接') from exc
        if not -.3 < self.age(tf.header.stamp) < 1.5:
            raise RuntimeError('车在地图上的位置已过期')
        t = tf.transform
        return t.translation.x, t.translation.y, heading(t.rotation)


def verify_identity():
    identity = json.loads((ROOT/'identity.json').read_text())
    if (identity['wlan_mac'] != Path('/sys/class/net/wlan0/address').read_text().strip()
            or identity['domain'] != os.getenv('ROS_DOMAIN_ID', '0')):
        raise RuntimeError('小车身份或 ROS 域和部署记录不一致')


def run(args):
    verify_identity()
    with (ROOT/'keyboard.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        survey = Survey()
        try:
            survey.prepare(args.apply)
            end = time.monotonic()+18
            while True:
                survey.pump()
                try:
                    pose = survey.pose()
                    break
                except RuntimeError:
                    if time.monotonic() >= end:
                        raise
                time.sleep(.05)
            start = pose[:2]
            home = survey.odom[:2]
            visits = [start]
            travelled = 0.
            plan = goal(survey.grid, pose, start, survey.points(), visits,
                        args.radius, args.turn_limit, args.distance)
            if not plan:
                raise RuntimeError('当前地图和雷达没有共同验证到可安全前进的探索点')
            print(f'【方案】第一段转向 {math.degrees(plan[0]):.0f}°，前进 {plan[1]:.2f} 米', flush=True)
            if not args.apply:
                print('【检查完成】未发送速度', flush=True)
                return
            survey.start_publishing()
            finish = time.monotonic()+args.seconds
            while time.monotonic() < finish and plan:
                travelled += survey.segment(*plan, start, home, args.radius)
                survey.verify_stopped()
                pose = survey.pose()
                visits.append(pose[:2])
                print(f'【探索】累计里程 {travelled:.3f} 米，已停车重新规划', flush=True)
                if args.distance-travelled < .10:
                    break
                plan = goal(survey.grid, pose, start, survey.points(), visits,
                            args.radius, args.turn_limit, args.distance-travelled)
            survey.stop()
            print(f'【探索结束】自动行驶 {travelled:.3f} 米，尝试保存实时地图', flush=True)
            subprocess.run(['bash', 'save_map.sh'], cwd=ROOT, check=True, timeout=24)
        finally:
            survey.stop()
            survey.n.destroy_node()
            rclpy.try_shutdown()


def stop(*_):
    raise KeyboardInterrupt


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--radius', type=float, default=1.4)
    parser.add_argument('--distance', type=float, default=3.)
    parser.add_argument('--seconds', type=int, default=130)
    parser.add_argument('--turn-limit', type=int, default=180)
    args = parser.parse_args()
    if not (.35 <= args.radius <= 3 and .12 <= args.distance <= 12
            and 10 <= args.seconds <= 300 and 0 <= args.turn_limit <= 180):
        parser.error('请在允许的近程范围内设置活动半径、路程和时长')
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        run(args)
    except KeyboardInterrupt:
        print('【结束】已请求停车，SLAM 可保持运行并手动保存', flush=True)
        raise SystemExit(130)
    except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as error:
        print(f'【停止】{error}', flush=True)
        raise SystemExit(2)
