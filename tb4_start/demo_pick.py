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

from arm_control import Arm, IDS, ROOT, Station, emit, identity, port
from bottle_pick import HOLD_CURRENT, observe, save_record


def positions(state):
    return [state[motor]["pos"] for motor in IDS]


def near(actual, expected, tolerance=12):
    return max(abs(a - b) for a, b in zip(actual, expected)) <= tolerance


class Camera:
    def __init__(self, station, reference_path, origin=(167, 198)):
        self.station = station
        self.latest = None
        self.reference = cv2.imread(str(reference_path))
        if self.reference is None or self.reference.shape != (250, 250, 3):
            raise ValueError("参考图必须是本车 250×250 相机帧")
        x, y = self.origin = tuple(origin)
        if not (110 <= x <= 188 and 185 <= y <= 208):
            raise ValueError("瓶身参考图坐标超出可用区域")
        self.template = self.reference[y : y + 37, x : x + 48]
        self.cap = self.reference[y - 57 : y - 36, x + 11 : x + 39]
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
        if len(images) != count:
            raise RuntimeError("未取得足够的新鲜相机帧")
        return images

    def bottle_label(self, image, *, lifted=False):
        x0, y0 = self.origin
        top = y0 - (55 if lifted else 9)
        left = x0 - 10
        area = image[top:249, left : x0 + 62]
        scores = cv2.matchTemplate(area, self.template, cv2.TM_CCOEFF_NORMED)
        _, quality, _, (x, y) = cv2.minMaxLoc(scores)
        return x + left, y + top, quality

    def check(self, *, empty=False, lifted=False, cap=False, lift_min=0.62):
        failure = None
        for _ in range(4):
            try:
                return self.check_once(empty=empty, lifted=lifted, cap=cap, lift_min=lift_min)
            except ValueError as error:
                failure = error
                time.sleep(0.5)
        raise RuntimeError(str(failure))

    def check_once(self, *, empty=False, lifted=False, cap=False, lift_min=0.62):
        images = self.frames()
        x0, y0 = self.origin
        matched = [self.bottle_label(image, lifted=lifted) for image in images]
        if empty:
            if any(score >= 0.70 for _, _, score in matched):
                raise ValueError("参考抓取区域仍可见瓶身标签")
        elif lifted:
            if any(
                not (abs(x - x0) <= 8 and y0 - 54 <= y <= y0 - 14 and score >= lift_min)
                for x, y, score in matched
            ):
                raise ValueError("没有从相机确认瓶身标签随夹爪抬升")
        elif any(
            not (abs(x - x0) <= 7 and abs(y - y0) <= 9 and score >= 0.70)
            for x, y, score in matched
        ):
            raise ValueError("当前瓶身与示范时的像素位置、尺寸或外观不一致")
        if cap:
            for image in images:
                score = cv2.matchTemplate(
                    image[y0 - 64 : y0 - 28, x0 + 2 : x0 + 47], self.cap, cv2.TM_CCOEFF_NORMED
                )
                _, quality, _, (x, y) = cv2.minMaxLoc(score)
                if not (3 <= x <= 15 and 2 <= y <= 16 and quality >= 0.67):
                    raise ValueError("瓶盖位置或比例与示范不符")
        emit(
            "【图像核对】",
            empty=empty,
            lifted=lifted,
            labels=[(x, y, round(score, 3)) for x, y, score in matched],
        )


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
        if any(not lo - 2 <= state[i]["pos"] <= hi + 2 for i, (lo, hi) in self.bounds.items()):
            raise RuntimeError("舵机离开回放行程")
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
        if not low <= position <= high:
            raise ValueError("轨迹目标超出已读取的舵机行程")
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
                if any(
                    abs(state[i]["pos"] - reference[i - 11]) > 16 for i in IDS if i != motor
                ):
                    raise RuntimeError("非动作关节偏离该段轨迹")
                if (
                    self.contact is not None
                    and motor != 15
                    and abs(state[15]["pos"] - self.contact) > 9
                ):
                    raise RuntimeError("抬升过程中夹爪位置偏移")
                row = state[motor]
                actual = row["pos"]
                if not min(start, target) - 12 <= actual <= max(start, target) + 12:
                    raise RuntimeError(f"{motor} 号舵机越出当前短步")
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
                if stalled > 2:
                    raise RuntimeError(
                        f"{label}连续跟随不足，{motor} 号目标 {target}，实际 {actual}"
                    )
                self.arm.write(motor, 116, 4, actual)
                step = max(12, step - 6)
                emit("【保持后减步重试】", name=label, id=motor, position=actual, step=step)
                time.sleep(0.18)
                continue
            stalled = 0
        raise RuntimeError(f"{label}超出短步预算")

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
    if not near(current[:4], expected) or not 2460 <= current[4] <= 2504:
        raise RuntimeError("当前夹持姿态与已验证的抬升终点不符")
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
    if abs(before_open[15]["pos"] - replay.contact) > 9:
        raise RuntimeError("放下时夹爪反馈偏离")
    replay.move("放稳后张开夹爪", 15, cfg["hover"][4])
    replay.contact = None
    replay.move("抬回开爪高位", 13, cfg["hover"][2])
    replay.move("腕部回正", 14, cfg["hover"][3])
    camera.check(cap=True)
    emit("【放瓶通过】", final=positions(replay.sample()), min_voltage=replay.minimum_voltage)


def operate(mode, plan_path, station, arm, binding):
    raw_plan = plan_path.read_bytes()
    cfg = json.loads(raw_plan)
    if cfg["binding"] != binding:
        raise ValueError("示范记录与本车舵机总线或配置不符")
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
            at_high_plane = (
                near(start[:3], cfg["hover"][:3])
                and cfg["hover"][3] - 12 <= start[3] <= cfg["release"][3] + 12
                and cfg["release"][4] - 12 <= start[4] <= cfg["hover"][4] + 12
            )
            at_air_plane = (
                mode == "air-dry"
                and near(start[:2], cfg["hover"][:2])
                and cfg["air_elbow"] - 12 <= start[2] <= cfg["hover"][2] + 12
                and abs(start[3] - cfg["aligned_wrist"]) <= 12
                and cfg["jaw_trial_target"] - 7 <= start[4] <= cfg["hover"][4] + 7
            )
            if not (near(start, cfg["release"]) or at_high_plane or at_air_plane):
                raise RuntimeError("当前姿态与录制的放瓶终点或开爪高位不符")
            camera.check(empty=mode == "dry", cap=mode == "air-dry")
            dry_report.unlink(missing_ok=True)
            if not near(start, cfg["hover"]):
                if not at_high_plane:
                    if mode == "dry":
                        replay.move("沿放瓶轨迹下移", 13, cfg["release_low_elbow"])
                        replay.move("腕部回到示范位置", 14, cfg["aligned_wrist"])
                    replay.move("接入示范高位", 13, cfg["hover"][2])
                replay.move("腕部回到接近起点", 14, cfg["hover"][3])
                replay.move("张开夹爪", 15, cfg["hover"][4])
        else:
            if (
                not dry_report.is_file()
                or json.loads(dry_report.read_text())["plan_sha256"] != fingerprint
            ):
                raise RuntimeError("本轨迹尚未通过空载测试")
            if not near(start, cfg["hover"]):
                recoverable = (
                    near(start[:2], cfg["hover"][:2])
                    and cfg["jaw_plane_elbow"] - 8 <= start[2] <= cfg["hover"][2] + 12
                    and abs(start[3] - cfg["aligned_wrist"]) <= 12
                    and abs(start[4] - cfg["hover"][4]) <= 12
                )
                if not recoverable:
                    raise RuntimeError("当前位置无法沿示范路径回到开爪高位")
                camera.check()
                replay.move("退到示范高位复核", 13, cfg["hover"][2])
                replay.move("腕部回正", 14, cfg["hover"][3])
            camera.check(cap=True)
            reference = cfg.get("bottle_xyz")
            if reference:
                target = observe(station)
                if sum((target[k] - reference[k]) ** 2 for k in "xyz") ** 0.5 > 0.020:
                    raise RuntimeError("瓶身深度位置与本车示范位置不一致")
        if not near(positions(replay.sample()), cfg["hover"]):
            raise RuntimeError("开爪高位反馈与示范不符")
        replay.move("腕部对齐", 14, cfg["aligned_wrist"])
        approach = cfg["air_elbow"] if mode == "air-dry" else cfg["jaw_plane_elbow"]
        replay.move("下探", 13, approach, expected=approach)
        if abs(positions(replay.sample())[2] - approach) > 12:
            raise RuntimeError("下探后的肘关节位置和示范不符")
        if mode == "live":
            camera.check()
        if mode == "air-dry":
            camera.check(cap=True)
        replay.set_grip_current()
        replay.move("合爪", 15, cfg["jaw_trial_target"], clamp=mode == "live")
        if mode == "live" and replay.contact is None:
            raise RuntimeError("合爪未确认瓶身接触，保持当前高度")
        lift = cfg["hover"][2] if mode == "air-dry" else cfg["lift_elbow"]
        replay.move("抬升", 13, lift)
        if mode in ("dry", "air-dry"):
            measured = positions(replay.sample())
            replay.move("空载回到高位", 13, cfg["hover"][2])
            replay.move("腕部回正", 14, cfg["hover"][3])
            replay.move("张开夹爪", 15, cfg["hover"][4])
            final = positions(replay.sample())
            if not near(final, cfg["hover"]):
                raise RuntimeError("空载回放结束姿态未回到起点")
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
