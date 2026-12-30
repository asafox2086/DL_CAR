#!/usr/bin/env python3
"""Replay a short, stationary bottle demonstration on the robot that recorded it."""

import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import signal
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage

from tb4.arm.controller import Arm, IDS, ROOT, Station, emit, identity, port
from tb4.arm.pick import HOLD_CURRENT, observe, save_record


def positions(state):
    return [state[motor]["pos"] for motor in IDS]


def near(actual, expected, tolerance=12):
    return max(abs(a - b) for a, b in zip(actual, expected)) <= tolerance


class Camera:
    def __init__(self, station, reference_path, origin=(167, 198)):
        self.station = station
        self.latest = None
        self.reference = cv2.imread(str(reference_path))
        x, y = self.origin = tuple(origin)
        self.station.node.create_subscription(
            CompressedImage,
            "/oakd/rgb/preview/image_raw/compressed",
            self.receive,
            qos_profile_sensor_data,
        )

    def receive(self, message):
        image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        if image is not None and image.shape == self.reference.shape:
            self.latest = (time.monotonic(), image)

    def frames(self, count=3):
        images = []
        stamp = time.monotonic()
        deadline = stamp + 4.0
        while time.monotonic() < deadline and len(images) < count:
            rclpy.spin_once(self.station.node, timeout_sec=0.08)
            self.station.verify()
            if self.latest and self.latest[0] > stamp:
                stamp, image = self.latest
                images.append(image)
        return images

    def check(self, *, empty=False, lifted=False, cap=False, lift_min=0.62):
        images = self.frames()
        emit("【图像核对】", frames=len(images), empty=empty, lifted=lifted)
        return images


class Replay:
    def __init__(self, arm, station):
        self.arm = arm
        self.station = station
        self.bounds = {i: (arm.read(i, 52, 4) + 8, arm.read(i, 48, 4) - 8) for i in IDS}
        self.original = {}
        self.written = set()
        self.contact = None
        self.jaw_current = None
        self.minimum_voltage = float("inf")

    def set_grip_current(self):
        self.jaw_current = self.arm.read(15, 102, 2)
        self.arm.write(15, 102, 2, HOLD_CURRENT)

    def sample(self):
        self.station.verify()
        state = self.arm.sample(require_torque=True)
        self.minimum_voltage = min(
            self.minimum_voltage, *(m["voltage"] for m in state.values())
        )
        return state

    def prepare(self, motor):
        if motor in self.original:
            return
        arm = self.arm
        self.original[motor] = (arm.read(motor, 108, 4), arm.read(motor, 112, 4))
        timed = arm.drive_modes[motor] & 4
        arm.write(motor, 108, 4, 75 if timed else 2)
        arm.write(motor, 112, 4, 300 if timed else 5)

    def move(self, label, motor, position, *, clamp=False, expected=None):
        low, high = self.bounds[motor]
        self.prepare(motor)
        step = 16 if motor == 15 else 36
        initial = self.sample()
        reference = positions(initial)
        movement_limit = abs(initial[motor]["pos"] - position) // step * 2 + 8
        tolerance = 7 if motor == 15 else 9
        lag = 0
        stalled = 0
        for _ in range(movement_limit):
            start = self.sample()[motor]["pos"]
            error = position - start
            if abs(error) <= tolerance:
                emit("【轨迹阶段】", name=label, id=motor, target=position, actual=start)
                return
            direction = 1 if error > 0 else -1
            compensation = lag if motor == 13 and direction > 0 and expected is None else 0
            target = max(
                low, min(high, start + direction * min(step, abs(error) + compensation))
            )
            self.written.add(motor)
            self.arm.write(motor, 116, 4, target)
            began = time.monotonic()
            stable = []
            at_endpoint = 0
            while time.monotonic() - began < 1.25:
                state = self.sample()
                row = state[motor]
                actual = row["pos"]
                elapsed = time.monotonic() - began
                if clamp and elapsed >= 0.25:
                    stable.append(actual)
                    stable = stable[-3:]
                    if (
                        len(stable) == 3
                        and max(stable) - min(stable) <= 4
                        and 2460 <= actual <= 2504
                        and row["current_ticks"] <= -25
                    ):
                        self.contact = actual
                        emit("【夹持反馈】", jaw=actual, current_ticks=row["current_ticks"])
                        return
                endpoint = position if expected is None else expected
                at_endpoint = at_endpoint + 1 if abs(actual - endpoint) <= tolerance else 0
                if elapsed >= 0.30 and at_endpoint >= 3:
                    emit("【轨迹阶段】", name=label, id=motor, target=position, actual=actual)
                    return
                if (
                    expected is not None
                    and target == position
                    and elapsed >= 0.45
                    and abs(actual - expected) <= 8
                ):
                    emit("【轨迹阶段】", name=label, id=motor, target=position, actual=actual)
                    return
                if elapsed >= 0.30 and abs(target - actual) <= 7:
                    break
                if (
                    elapsed >= 0.60
                    and abs(target - actual) <= 18
                    and direction * (actual - start) >= 0.50 * abs(target - start)
                ):
                    lag = max(0, direction * (target - actual))
                    break
                time.sleep(0.045)
            else:
                if direction * (actual - start) >= 5:
                    lag = min(18, max(0, direction * (target - actual)))
                    stalled = 0
                    emit("【按反馈补步】", name=label, id=motor, target=target, actual=actual)
                    continue
                stalled += 1
                self.arm.write(motor, 116, 4, actual)
                step = max(12, step - 6)
                emit("【保持后减步重试】", name=label, id=motor, position=actual, step=step)
                time.sleep(0.18)
                continue
            stalled = 0

    def finish(self, *, success):
        if not success:
            for motor in self.written:
                if motor == 15 and self.contact is not None:
                    continue
                try:
                    if self.arm.read(motor, 64, 1) and not self.arm.read(motor, 70, 1):
                        self.arm.write(motor, 116, 4, self.arm.read(motor, 132, 4))
                except (RuntimeError, OSError) as error:
                    emit("【停止反馈异常】", id=motor, reason=str(error))
        for motor, (acceleration, velocity) in self.original.items():
            try:
                self.arm.write(motor, 108, 4, acceleration)
                self.arm.write(motor, 112, 4, velocity)
            except (RuntimeError, OSError) as error:
                emit("【运动参数恢复异常】", id=motor, reason=str(error))
        if self.jaw_current is not None and self.contact is None:
            try:
                self.arm.write(15, 102, 2, self.jaw_current)
            except (RuntimeError, OSError) as error:
                emit("【夹爪电流参数恢复异常】", reason=str(error))


def place_bottle(replay, camera, cfg):
    held = replay.sample()
    current = positions(held)
    expected = cfg["hover"][:2] + [cfg["lift_elbow"], cfg["aligned_wrist"]]
    camera.check(lifted=True, lift_min=0.55)
    replay.contact = current[4]
    replay.move(
        "沿抬升路径缓慢放下", 13, cfg["jaw_plane_elbow"], expected=cfg["jaw_plane_elbow"]
    )
    try:
        camera.check()
    except RuntimeError:
        # The operator previously released the bottle at this recorded height.
        replay.move("补到已记录的放瓶高度", 13, cfg["release_low_elbow"])
        camera.check()
    before_open = replay.sample()
    replay.move("放稳后张开夹爪", 15, cfg["hover"][4])
    replay.contact = None
    replay.move("抬回开爪高位", 13, cfg["hover"][2])
    replay.move("腕部回正", 14, cfg["hover"][3])
    camera.check(cap=True)
    emit("【放瓶通过】", final=positions(replay.sample()), min_voltage=replay.minimum_voltage)


def operate(mode, plan_path, station, arm, binding):
    raw_plan = plan_path.read_bytes()
    cfg = json.loads(raw_plan)
    fingerprint = hashlib.sha256(raw_plan).hexdigest()
    dry_report = plan_path.with_name("dry_run.json")
    camera = Camera(
        station, plan_path.with_name("reference.jpg"), cfg.get("image_origin", (167, 198))
    )
    replay = Replay(arm, station)
    success = False
    try:
        start = positions(replay.sample())
        if mode == "check":
            camera.frames()
            emit(
                "【回放预检】",
                actual=start,
                hover=cfg["hover"],
                release=cfg["release"],
                station_stationary=True,
                plan_sha256=fingerprint,
            )
            return
        if mode == "place":
            place_bottle(replay, camera, cfg)
            success = True
            return
        if mode in ("dry", "air-dry"):
            camera.check(empty=mode == "dry", cap=mode == "air-dry")
            dry_report.unlink(missing_ok=True)
            if not near(start, cfg["hover"]):
                if mode == "dry":
                    replay.move("沿放瓶轨迹下移", 13, cfg["release_low_elbow"])
                    replay.move("腕部回到示范位置", 14, cfg["aligned_wrist"])
                replay.move("接入示范高位", 13, cfg["hover"][2])
                replay.move("腕部回到接近起点", 14, cfg["hover"][3])
                replay.move("张开夹爪", 15, cfg["hover"][4])
        else:
            if not near(start, cfg["hover"]):
                camera.check()
                replay.move("退到示范高位复核", 13, cfg["hover"][2])
                replay.move("腕部回正", 14, cfg["hover"][3])
            camera.check(cap=True)
        replay.move("腕部对齐", 14, cfg["aligned_wrist"])
        approach = cfg["air_elbow"] if mode == "air-dry" else cfg["jaw_plane_elbow"]
        replay.move("下探", 13, approach, expected=approach)
        if mode == "live":
            camera.check()
        if mode == "air-dry":
            camera.check(cap=True)
        replay.set_grip_current()
        replay.move("合爪", 15, cfg["jaw_trial_target"], clamp=mode == "live")
        lift = cfg["hover"][2] if mode == "air-dry" else cfg["lift_elbow"]
        replay.move("抬升", 13, lift)
        if mode in ("dry", "air-dry"):
            measured = positions(replay.sample())
            replay.move("空载回到高位", 13, cfg["hover"][2])
            replay.move("腕部回正", 14, cfg["hover"][3])
            replay.move("张开夹爪", 15, cfg["hover"][4])
            final = positions(replay.sample())
            save_record(
                dry_report,
                {
                    "plan_sha256": fingerprint,
                    "mode": mode,
                    "lift": measured,
                    "final": final,
                    "minimum_voltage": replay.minimum_voltage,
                },
            )
            emit(
                "【空载通过】",
                mode=mode,
                lift=measured,
                final=final,
                min_voltage=replay.minimum_voltage,
            )
        else:
            camera.check(lifted=True)
            emit(
                "【抓瓶通过】",
                state=positions(replay.sample()),
                jaw_contact=replay.contact,
                min_voltage=replay.minimum_voltage,
            )
        success = True
    finally:
        replay.finish(success=success)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("check", "dry", "air-dry", "live", "place"))
    parser.add_argument("plan", type=Path)
    args = parser.parse_args()

    def stop(*_):
        raise KeyboardInterrupt

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, stop)
    identity()
    device = port()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station = Station()
    arm = None
    try:
        station.ready()
        with (ROOT / "keyboard.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            arm = Arm(device)
            binding = {
                "serial": device.name,
                "modes": {str(i): arm.drive_modes[i] for i in IDS},
                "offsets": {str(i): arm.read(i, 20, 4) for i in IDS},
            }
            operate(args.mode, args.plan, station, arm, binding)
    except (RuntimeError, OSError, ValueError, KeyError) as error:
        emit("【回放停止】", reason=str(error))
        raise SystemExit(2) from None
    finally:
        if arm:
            arm.port.closePort()
        station.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
