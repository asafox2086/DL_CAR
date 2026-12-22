"""Turn a stowed TurtleBot4 in place and stop on a confirmed Atlas bottle."""

import argparse
from collections import Counter, deque
import fcntl
import json
import math
from pathlib import Path
import signal
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from arm_control import identity
from keyboard import NativeProbe, obstacle_problem

ROOT = Path(__file__).resolve().parent


def report(event, **details):
    print(json.dumps({"event": event, **details}, ensure_ascii=False), flush=True)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Scan:
    def __init__(self, probe):
        self.probe = probe
        self.node = probe.n
        self.pose = None
        self.frames = deque(maxlen=12)
        self.last_stamp = None
        self.labels = Counter()
        self.total = 0
        self.recent_commands = deque(maxlen=10)
        self.foreign_command = 0.0
        self.publisher = None
        self.heading = 0.0
        self.node.create_subscription(Odometry, "/odom", self.odom, qos_profile_sensor_data)
        self.node.create_subscription(String, "/atlas/yolo/detections", self.detection, 10)
        self.node.create_subscription(Twist, "/cmd_vel", self.velocity, qos_profile_sensor_data)

    def odom(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = time.monotonic(), yaw, p.x, p.y

    def velocity(self, message):
        now = time.monotonic()
        angular = message.angular.z
        expected = any(
            now - sent < 0.2 and abs(angular - value) < 1e-6
            for sent, value in list(self.recent_commands)
        )
        if abs(message.linear.x) > 0.001 or (abs(angular) > 0.001 and not expected):
            self.foreign_command = now

    def detection(self, message):
        try:
            frame = json.loads(message.data)
            stamp = frame.get("source_stamp", {})
            key = stamp.get("sec"), stamp.get("nanosec")
            if frame.get("status") != "ok" or key == self.last_stamp or None in key:
                return
            source_time = key[0] + key[1] * 1e-9
            if not -0.25 < self.node.get_clock().now().nanoseconds * 1e-9 - source_time < 1.7:
                return
            self.last_stamp = key
            self.total += 1
            found = []
            for item in frame["detections"]:
                label = item.get("label", "")
                self.labels[label] += 1
                box, confidence = item.get("bbox"), item.get("confidence", 0.0)
                if (
                    label != "bottle"
                    or not isinstance(box, list)
                    or len(box) != 4
                    or confidence < 0.30
                ):
                    continue
                if all(math.isfinite(v) for v in box) and box[2] > box[0] and box[3] > box[1]:
                    found.append(
                        dict(
                            conf=confidence,
                            bbox=box,
                            center=(
                                (box[0] + box[2]) / (2 * frame["image_width"]),
                                (box[1] + box[3]) / (2 * frame["image_height"]),
                            ),
                        )
                    )
            self.frames.append((time.monotonic(), source_time, found, frame.get("model")))
        except (TypeError, ValueError, KeyError, ZeroDivisionError):
            pass

    def ready(self):
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            endpoints = self.node.get_publishers_info_by_topic("/cmd_vel")
            own = [e for e in endpoints if e.node_name == self.node.get_name()]
            if (
                own
                and self.pose
                and self.frames
                and self.node.get_subscriptions_info_by_topic("/cmd_vel")
            ):
                return
            time.sleep(0.05)
        raise RuntimeError(
            "velocity endpoint, odometry or Atlas frames did not become available"
        )

    def check(self):
        now = time.monotonic()
        reason = self.probe.readiness((0.0, 0.22)) or obstacle_problem(
            self.probe.points(), 0.0, 0.22, clearance=0.17
        )
        if reason:
            raise RuntimeError(reason)
        if self.pose is None or now - self.pose[0] > 0.6:
            raise RuntimeError("odometry is stale")
        if not self.frames or now - self.frames[-1][0] > 2.0:
            raise RuntimeError("fresh Atlas frames are unavailable")
        if now - self.foreign_command < 1.0:
            raise RuntimeError("another controller is sending velocity commands")
        return self.pose

    def command(self, angular=0.0):
        msg = Twist()
        msg.angular.z = angular
        self.recent_commands.append((time.monotonic(), angular))
        self.publisher.publish(msg)

    def watch(self, duration=1.3):
        self.command()
        start = time.monotonic()
        source_after = self.node.get_clock().now().nanoseconds * 1e-9 + 0.12
        while time.monotonic() - start < duration:
            self.check()
            self.command()
            recent = [
                row for row in list(self.frames) if row[0] >= start and row[1] >= source_after
            ][-3:]
            if len(recent) == 3 and all(row[2] for row in recent):
                for candidate in recent[-1][2]:
                    group = [
                        min(row[2], key=lambda b: math.dist(b["center"], candidate["center"]))
                        for row in recent
                    ]
                    if all(
                        math.dist(item["center"], candidate["center"]) < 0.14 for item in group
                    ):
                        scores = [item["conf"] for item in group]
                        return dict(
                            count=3,
                            confidence=[round(min(scores), 3), round(max(scores), 3)],
                            bbox=candidate["bbox"],
                            model=recent[-1][3],
                        )
            time.sleep(0.04)
        return None

    def run(self):
        start = self.check()
        last_yaw = start[1]
        deadline = time.monotonic() + 76.0
        found = self.watch()
        for segment in range(1, 9):
            if found:
                break
            target = segment * math.pi / 4
            while self.heading < target - 0.025:
                if time.monotonic() >= deadline:
                    raise RuntimeError("scan time limit reached")
                current = self.check()
                self.heading += wrap(current[1] - last_yaw)
                last_yaw = current[1]
                if (
                    self.heading < -0.10
                    or math.hypot(current[2] - start[2], current[3] - start[3]) > 0.10
                ):
                    raise RuntimeError("unexpected base movement")
                recent = list(self.frames)[-2:]
                if len(recent) == 2 and all(row[2] for row in recent):
                    found = self.watch()
                    if found:
                        break
                remaining = target - self.heading
                if remaining > 0.025:
                    self.command(min(0.22, max(0.09, remaining * 0.85)))
                time.sleep(0.05)
            if not found:
                found = self.watch()
            current = self.check()
            self.heading += wrap(current[1] - last_yaw)
            last_yaw = current[1]
            report(
                "scan_view",
                segment=segment,
                angle_deg=round(math.degrees(self.heading), 1),
                frames=self.total,
                found=bool(found),
            )
        report(
            "scan_complete",
            found=found,
            angle_deg=round(math.degrees(self.heading), 1),
            frames=self.total,
            labels=dict(self.labels),
            translation_m=round(
                math.hypot(self.pose[2] - start[2], self.pose[3] - start[3]), 3
            ),
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-stowed", action="store_true", required=True)
    parser.parse_args()

    def interrupt(*_):
        raise KeyboardInterrupt

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    probe = NativeProbe(12)
    scan = executor = thread = lock = None
    try:
        identity()
        warmup_end = time.monotonic() + 3.0
        while time.monotonic() < warmup_end:
            rclpy.spin_once(probe.n, timeout_sec=0.10)
        settings = probe.parameters(
            "motion_control", ["safety_override", "wheels_stop_threshold_sec"]
        )
        if (
            settings["safety_override"] != "none"
            or not 0 < settings["wheels_stop_threshold_sec"] <= 0.5
        ):
            raise RuntimeError("base safety settings failed checks")
        if not probe.preflight(22):
            raise RuntimeError("base preflight failed")
        lock = (ROOT / "keyboard.lock").open("a")
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        scan = Scan(probe)
        scan.publisher = probe.n.create_publisher(Twist, "/cmd_vel", 10)
        executor = SingleThreadedExecutor()
        executor.add_node(probe.n)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        scan.ready()
        scan.run()
    except BaseException as error:
        report(
            "scan_stopped",
            reason=str(error) or type(error).__name__,
            angle_deg=round(math.degrees(scan.heading), 1) if scan else 0.0,
        )
        raise SystemExit(2) from error
    finally:
        if scan and scan.publisher:
            for _ in range(12):
                scan.command()
                time.sleep(0.025)
            report("stop_sent", odometry=probe.values.get("odom"))
        if executor:
            executor.shutdown(timeout_sec=2)
        if thread:
            thread.join(timeout=2)
        probe.n.destroy_node()
        rclpy.try_shutdown()
        if lock:
            lock.close()


if __name__ == "__main__":
    main()
