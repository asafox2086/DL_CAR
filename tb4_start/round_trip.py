"""Stationary preflight or a short odometry-controlled reversing round trip."""

import argparse
import fcntl
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from arm_control import Arm, ROOT, identity, port
from auto_survey import GuardedDrive, wrap
from keyboard import emit
from native_keyboard_policy import MIN_BATTERY_PERCENT, base_problem, obstacle_problem


class RoundTrip(GuardedDrive):
    def __init__(self, arm, radius, supervised_no_scan=False, arm_log=None):
        super().__init__()
        self.arm = arm
        self.radius = radius
        self.arm_reference = None
        self.last_arm_read = 0.0
        self.supervised_no_scan = supervised_no_scan
        self.retreat_only = True
        self.arm_log = arm_log

    def readiness(self, command=None):
        if self.supervised_no_scan or self.retreat_only:
            issue = base_problem(
                self.values,
                self.fresh,
                time.monotonic(),
                command,
                require_scan=not self.supervised_no_scan,
                allow_front_retreat=self.retreat_only,
            )
            if issue or self.supervised_no_scan:
                return issue
            age = self.n.get_clock().now().nanoseconds / 1e9 - self.stamps.get("scan", 0)
            if not -0.3 < age < 0.7:
                return "雷达原始采样时间过期"
            try:
                self.points()
            except Exception:
                return "雷达坐标变换未就绪"
            return None
        return super().readiness(command)

    def guard(self, linear, angular):
        self.pump()
        issue = self.readiness((linear, angular))
        if issue:
            raise RuntimeError(issue)
        scan_available = (
            self.scan is not None
            and self.fresh.problem("scan", time.monotonic(), 0.7, clock_offset_check=False)
            is None
        )
        if not self.supervised_no_scan or scan_available:
            points = self.points()
            issue = obstacle_problem(points, linear, angular, radius=self.radius)
            if issue:
                raise RuntimeError(issue)
        if time.monotonic() - self.last_arm_read >= 0.25:
            state = self.arm.sample(require_torque=True)
            if self.arm_log:
                self.arm_log.write(
                    json.dumps({"stamp_ns": time.time_ns(), "state": state}) + "\n"
                )
                self.arm_log.flush()
            for motor, row in state.items():
                if abs(row["pos"] - self.arm_reference[motor]) > 15:
                    raise RuntimeError(f"{motor} 号机械臂关节有位移，停止底盘")
            self.last_arm_read = time.monotonic()

    def translation(self, origin, target, direction):
        x0, y0, yaw0 = origin
        cos_yaw, sin_yaw = math.cos(yaw0), math.sin(yaw0)
        deadline = time.monotonic() + 0.25 / 0.035 + 8
        try:
            while time.monotonic() < deadline:
                max_speed = 0.035 if self.supervised_no_scan else 0.04
                self.guard(direction * max_speed, 0.0)
                x, y, yaw = self.pose()
                along = (x - x0) * cos_yaw + (y - y0) * sin_yaw
                cross = -(x - x0) * sin_yaw + (y - y0) * cos_yaw
                remaining = direction * (target - along)
                if abs(cross) > 0.035 or abs(wrap(yaw - yaw0)) > 0.10 or abs(along) > 0.28:
                    raise RuntimeError("直线路径或朝向偏离")
                if remaining <= 0.009:
                    return
                self.velocity(direction * min(max_speed, max(0.018, remaining)), 0.0)
                time.sleep(0.04)
            raise RuntimeError("直线运行超时")
        finally:
            self.stop()
            self.verify_stopped()

    def rotation(self, target):
        start = self.pose()
        deadline = time.monotonic() + 15
        try:
            while time.monotonic() < deadline:
                self.pump()
                pose = self.pose()
                error = wrap(target - pose[2])
                if abs(error) <= 0.035:
                    return
                if math.dist(pose[:2], start[:2]) > 0.035:
                    raise RuntimeError("原地转向产生过多平移")
                max_speed = 0.12 if self.supervised_no_scan else 0.16
                speed = math.copysign(min(max_speed, max(0.055, abs(error))), error)
                self.guard(0.0, speed)
                self.velocity(0.0, speed)
                time.sleep(0.04)
            raise RuntimeError("转向超时")
        finally:
            self.stop()
            self.verify_stopped()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--apply", action="store_true")
    parser.add_argument("--distance", type=float, default=0.15)
    parser.add_argument("--angle", type=float, default=30.0)
    parser.add_argument("--radius", type=float, default=0.50)
    parser.add_argument("--supervised-no-scan", action="store_true")
    parser.add_argument("--turn-only", action="store_true")
    parser.add_argument("--arm-log", type=Path)
    args = parser.parse_args()
    if not (
        0.05 <= args.distance <= 0.25 and 10 <= args.angle <= 45 and 0.4 <= args.radius <= 0.7
    ):
        parser.error("短程测试参数超出范围")

    def interrupt(*_):
        raise KeyboardInterrupt

    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, interrupt)

    identity()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    arm = None
    arm_log = None
    drive = None
    try:
        with (ROOT / "keyboard.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            arm = Arm(port())
            arm_log = args.arm_log.open("x", encoding="utf-8") if args.arm_log else None
            drive = RoundTrip(arm, args.radius, args.supervised_no_scan, arm_log)
            drive.retreat_only = not args.turn_only
            drive.arm_reference = {
                i: row["pos"] for i, row in arm.sample(require_torque=True).items()
            }
            emit(
                "路线预检",
                battery_threshold=MIN_BATTERY_PERCENT,
                distance=args.distance,
                angle=args.angle,
                arm_positions=drive.arm_reference,
                motion_requested=args.apply,
                supervised_no_scan=args.supervised_no_scan,
                turn_only=args.turn_only,
            )
            drive.prepare(args.apply)
            drive.guard(0.0, 0.12) if args.turn_only else drive.guard(-0.04, 0.0)
            origin = drive.pose()
            emit("已核对起点", odom=origin, battery=drive.values["battery"])
            if not args.apply:
                return
            drive.start_publishing()
            if args.turn_only:
                drive.rotation(origin[2] + math.radians(args.angle))
                final = drive.pose()
                emit(
                    "左转完成",
                    origin=origin,
                    final=final,
                    position_error=math.dist(origin[:2], final[:2]),
                    turned_deg=math.degrees(wrap(final[2] - origin[2])),
                    battery=drive.values["battery"],
                )
                return
            drive.translation(origin, -args.distance, -1)
            emit("后退完成", odom=drive.pose())
            drive.retreat_only = False
            drive.guard(0.0, 0.16)
            drive.rotation(origin[2] + math.radians(args.angle))
            emit("左转完成", odom=drive.pose())
            drive.rotation(origin[2])
            emit("逆向转回完成", odom=drive.pose())
            drive.translation(origin, 0.0, 1)
            final = drive.pose()
            emit(
                "复走完成",
                origin=origin,
                final=final,
                position_error=math.dist(origin[:2], final[:2]),
                heading_error_deg=math.degrees(abs(wrap(final[2] - origin[2]))),
                battery=drive.values["battery"],
            )
    finally:
        if drive:
            drive.stop()
            drive.n.destroy_node()
        if arm:
            arm.port.closePort()
        if arm_log:
            arm_log.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError) as error:
        emit("未执行或已停止：" + str(error))
        raise SystemExit(2) from None
