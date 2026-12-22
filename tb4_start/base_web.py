#!/usr/bin/env python3
"""Operator-supervised base control through a local SSH tunnel."""

import argparse
import datetime
import fcntl
import json
import secrets
import signal
import threading
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage

from arm_control import Arm, ROOT, identity, port
from arm_web import Handler, Operator, Server
from native_keyboard_policy import MIN_BATTERY_PERCENT, base_problem, obstacle_problem
from keyboard import NativeProbe


class WebProbe(NativeProbe):
    def __init__(self):
        self.active_bumps = ()
        self.confirmed_bump = None
        super().__init__()

    def callback(self, name, message):
        super().callback(name, message)
        if name == "hazards":
            self.active_bumps = tuple(
                (
                    event.type,
                    event.header.frame_id,
                    event.header.stamp.sec,
                    event.header.stamp.nanosec,
                )
                for event in message.detections
            )
            if not self.active_bumps:
                self.confirmed_bump = None

    def supervised_readiness(self, command):
        values = self.values
        if self.confirmed_bump is not None and self.active_bumps == (self.confirmed_bump,):
            values = {**values, "hazards": {"count": 0, "types": [], "events": []}}
        issue = base_problem(values, self.fresh, time.monotonic(), command, require_scan=False)
        if issue:
            return issue
        if (
            command != (0.0, 0.0)
            and self.scan is not None
            and self.fresh.problem("scan", time.monotonic(), 0.7, clock_offset_check=False)
            is None
        ):
            try:
                return obstacle_problem(self.points(), *command, radius=0.50)
            except Exception:
                return "雷达数据或变换异常"
        return None


class BaseOperator(Operator):
    def __init__(self):
        super().__init__()
        self.base = {}
        self.blocker = ""

    def snapshot(self):
        data = super().snapshot()
        with self.lock:
            data.update(
                base=self.base, blocker=self.blocker, battery_threshold=MIN_BATTERY_PERCENT
            )
        return data


VELOCITIES = {"1": (0.04, 0.0), "2": (-0.04, 0.0), "3": (0.0, 0.14), "4": (0.0, -0.14)}


def serve(port_number, allow_reported_bump):
    identity()
    probe = WebProbe()
    operator = BaseOperator()
    arm = None
    publisher = None
    server = None
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M%S")
    directory = ROOT / "reports" / f"base_web_{stamp}"
    directory.mkdir(parents=True)

    def publish(linear=0.0, angular=0.0):
        if publisher:
            msg = Twist()
            msg.linear.x = linear
            msg.angular.z = angular
            publisher.publish(msg)

    try:
        with (ROOT / "keyboard.lock").open("a") as file_lock:
            fcntl.flock(file_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            arm = Arm(port())
            reference = {i: m["pos"] for i, m in arm.sample(require_torque=True).items()}
            try:
                settings = probe.parameters(
                    "motion_control", ["safety_override", "wheels_stop_threshold_sec"]
                )
            except RuntimeError:
                settings = probe.parameters(
                    "motion_control", ["safety_override", "wheels_stop_threshold_sec"]
                )
            if (
                settings["safety_override"] != "none"
                or not 0 < (settings["wheels_stop_threshold_sec"] or 0) <= 0.5
            ):
                raise RuntimeError("底盘原厂安全或超时停车设置未通过")
            probe.configure_periodic_hazards()
            probe.n.create_subscription(
                CompressedImage,
                "/oakd/rgb/preview/image_raw/compressed",
                operator.image,
                qos_profile_sensor_data,
            )
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                rclpy.spin_once(probe.n, timeout_sec=0.08)
                if probe.active_bumps and allow_reported_bump:
                    if len(probe.active_bumps) == 1 and probe.active_bumps[0][0] == 1:
                        bump = probe.active_bumps[0]
                        if (
                            bump[1] in ("bump_right", "bump_front_right")
                            and time.time() - (bump[2] + bump[3] / 1e9) > 10
                        ):
                            probe.confirmed_bump = bump
                if probe.supervised_readiness((0.0, 0.0)) is None:
                    break
            publisher = probe.n.create_publisher(Twist, "/cmd_vel", 10)
            with Server(("127.0.0.1", port_number), Handler) as server:
                server.operator = operator
                server.host = f"127.0.0.1:{port_number}"
                server.token, server.nonce = secrets.token_hex(24), secrets.token_hex(24)
                page = (ROOT / "base_web.html").read_text(encoding="utf-8")
                server.page = (
                    page.replace("__TOKEN__", server.token)
                    .replace("__NONCE__", server.nonce)
                    .encode()
                )
                threading.Thread(target=server.serve_forever, daemon=True).start()
                print(f"WEB_READY http://{server.host}/ RECORDS {directory}", flush=True)
                next_sample = 0.0
                state = {}
                last_logged_frame = None
                with (directory / "telemetry.jsonl").open("a", encoding="utf-8") as log:
                    while rclpy.ok():
                        for _ in range(35):
                            rclpy.spin_once(probe.n, timeout_sec=0)
                        now = time.monotonic()
                        command = VELOCITIES.get(operator.read(), (0.0, 0.0))
                        issue = probe.supervised_readiness(command)
                        if now >= next_sample:
                            next_sample = now + 0.25
                            try:
                                state = arm.sample(require_torque=True)
                                if any(
                                    abs(m["pos"] - reference[i]) > 15 for i, m in state.items()
                                ):
                                    raise RuntimeError("机械臂位置发生变化")
                            except (RuntimeError, OSError) as error:
                                operator.disable(str(error))
                                issue = str(error)
                                state = {}
                            with operator.lock:
                                frame = operator.camera
                            row = {
                                "stamp_ns": time.time_ns(),
                                "arm": state,
                                "base": probe.values,
                                "hazards": probe.active_bumps,
                                "command": command if not issue else (0.0, 0.0),
                                "confirmed_old_bump": probe.confirmed_bump,
                            }
                            if frame and now - frame[0] < 0.5 and frame[1] != last_logged_frame:
                                filename = f"rgb_{frame[1]}.jpg"
                                (directory / filename).write_bytes(frame[2])
                                row["image"] = filename
                                last_logged_frame = frame[1]
                            log.write(json.dumps(row) + "\n")
                            log.flush()
                        if not state:
                            issue = issue or "机械臂反馈未就绪"
                        if not probe.n.get_subscriptions_info_by_topic("/cmd_vel"):
                            issue = "底盘未连接速度指令"
                        if issue:
                            operator.disable(issue)
                            command = (0.0, 0.0)
                        with operator.lock:
                            operator.base = dict(probe.values)
                            operator.blocker = issue or ""
                            operator.ready = not bool(issue)
                            operator.issued = time.monotonic()
                        # Create 3 auto-undocks when dock receives any cmd_vel, so stay
                        # quiet while docked and no manual command is active.
                        docked = bool(probe.values.get("dock", {}).get("docked"))
                        if command != (0.0, 0.0) or not docked:
                            publish(*command)
                        time.sleep(0.035)
    finally:
        if publisher:
            docked = bool(probe.values.get("dock", {}).get("docked"))
            for _ in range(12):
                if not docked:
                    publish()
                time.sleep(0.025)
        if server:
            server.shutdown()
        if arm:
            arm.port.closePort()
        probe.n.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8093)
    parser.add_argument("--allow-reported-bump", action="store_true")
    args = parser.parse_args()

    def interrupt(*_):
        raise KeyboardInterrupt

    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        serve(args.port, args.allow_reported_bump)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
