"""Measure this TurtleBot's local encoder reference with wrist 14 read-only."""

import argparse
import fcntl
import json
import signal
from statistics import median
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from arm_control import Arm, ROOT, Station, identity, port

# Endpoints measured during this car's prior witnessed unloaded checks.
WINDOWS = {11: (3028, 3085), 12: (681, 702), 13: (3024, 3062), 15: (3051, 3075)}
STEP = {11: 10, 12: 8, 13: 6, 15: 10}
WRIST = 14
RECORD = ROOT / "passive_wrist_arm_calibration.json"


def emit(event, **data):
    print(json.dumps(dict(event=event, **data), ensure_ascii=False), flush=True)


class Calibration:
    def __init__(self, arm, station):
        self.arm = arm
        self.station = station
        self.reference = arm.sample(require_torque=True)
        self.active = None
        self.wrist_min = self.wrist_max = self.reference[WRIST]["pos"]
        self.voltage_min = min(row["voltage"] for row in self.reference.values())
        self.wrist_current_peak = 0
        self.samples = 0
        self.waypoints = {}

    def read(self):
        self.station.verify()
        state = self.arm.sample(require_torque=True)
        wrist = state[WRIST]
        self.samples += 1
        self.wrist_min = min(self.wrist_min, wrist["pos"])
        self.wrist_max = max(self.wrist_max, wrist["pos"])
        self.wrist_current_peak = max(self.wrist_current_peak, abs(wrist["current_ticks"]))
        self.voltage_min = min(self.voltage_min, *(row["voltage"] for row in state.values()))
        if (
            wrist["goal"] != self.reference[WRIST]["goal"]
            or abs(wrist["pos"] - self.reference[WRIST]["pos"]) > 4
        ):
            raise RuntimeError("14 号腕关节偏离参考位置")
        for axis, (lo, hi) in WINDOWS.items():
            pos = state[axis]["pos"]
            if not lo - 2 <= pos <= hi + 2:
                raise RuntimeError(f"{axis} 号离开此前实测范围")
            if axis != self.active and abs(pos - self.reference[axis]["pos"]) > 5:
                raise RuntimeError(f"非动作关节 {axis} 号出现位移")
        return state

    def write_target(self, axis, goal):
        if axis not in WINDOWS or not WINDOWS[axis][0] <= goal <= WINDOWS[axis][1]:
            raise ValueError("目标不在本车已验证的点动范围")
        self.arm.write(axis, 116, 4, goal)

    def settle(self, axis, commanded):
        self.write_target(axis, commanded)
        settled = []
        start = time.monotonic()
        while time.monotonic() - start < 1.65:
            state = self.read()
            if time.monotonic() - start >= 0.85:
                settled.append(state[axis]["pos"])
            time.sleep(0.04)
        if len(settled) < 3:
            raise RuntimeError("位置反馈不足，无法确认末端稳定")
        return round(median(settled[-5:]))

    def measure(self, axis, goal):
        self.active = axis
        self.read()
        attempts = [(goal, self.settle(axis, goal))]
        gap = goal - attempts[0][1]
        if abs(gap) > 5:
            if abs(gap) > 14:
                raise RuntimeError(f"{axis} 号目标跟随不足且差距过大，不做反向补偿")
            # Backlash compensation: command past the goal by the observed gap,
            # clamped to this car's verified window.
            corrected = max(WINDOWS[axis][0], min(WINDOWS[axis][1], goal + gap))
            attempts.append((corrected, self.settle(axis, corrected)))
        actual = attempts[-1][1]
        if abs(actual - goal) > 5:
            raise RuntimeError(f"{axis} 号反向补偿后仍跟随不足")
        sample = dict(
            goal=goal,
            position=actual,
            error=actual - goal,
            attempts=[dict(commanded=commanded, position=pos) for commanded, pos in attempts],
            compensated=len(attempts) > 1,
        )
        self.waypoints.setdefault(str(axis), []).append(sample)
        emit("waypoint", axis=axis, **sample)
        return actual

    def stop_active(self):
        axis = self.active
        if axis is None:
            return
        try:
            current = self.arm.read(axis, 132, 4)
            if (
                WINDOWS[axis][0] <= current <= WINDOWS[axis][1]
                and self.arm.read(axis, 64, 1)
                and not self.arm.read(axis, 70, 1)
            ):
                self.write_target(axis, current)
        except RuntimeError:
            pass

    def calibrate(self, recover_elbow=False):
        if recover_elbow:
            elbow_home = 3047
            if abs(self.reference[13]["pos"] - elbow_home) > 5:
                raise RuntimeError("13 号已离开上次停止位置附近，无法自动回到参考位")
            self.measure(13, elbow_home)
            self.reference[13] = self.read()[13]
            self.active = None
        goals = {i: self.reference[i]["goal"] for i in WINDOWS}
        if any(not WINDOWS[i][0] <= home <= WINDOWS[i][1] for i, home in goals.items()):
            raise RuntimeError("目前参考位不在此前已验证的范围")
        if any(abs(row["pos"] - row["goal"]) > 4 for row in self.reference.values()):
            raise RuntimeError("关节尚未停稳")
        for _ in range(5):
            self.read()
            time.sleep(0.08)
        axes = {}
        for axis in (15, 11, 13, 12):
            home = goals[axis]
            low, high = WINDOWS[axis]
            positive = self.measure(axis, min(high, home + STEP[axis]))
            first_return = self.measure(axis, home)
            negative = self.measure(axis, max(low, home - STEP[axis]))
            returned = self.measure(axis, home)
            self.active = None
            resolved = positive - first_return >= 3 and first_return - negative >= 2
            axes[axis] = dict(
                reference=returned,
                goal=home,
                positive=positive,
                negative=negative,
                return_error=returned - home,
                bidirectional_response=resolved,
            )
            emit("axis_finished", axis=axis, **axes[axis])
        self.read()
        return axes

    def wrist_summary(self):
        origin = self.reference[WRIST]["pos"]
        return dict(
            reference_ticks=origin,
            goal=self.reference[WRIST]["goal"],
            encoder_min=self.wrist_min,
            encoder_max=self.wrist_max,
            relative_degrees=[
                round(360 * (v - origin) / 4096, 4) for v in (self.wrist_min, self.wrist_max)
            ],
            peak_current_ticks=self.wrist_current_peak,
            torque=self.reference[WRIST]["torque"],
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--apply", action="store_true", help="Run only the measured local motion window"
    )
    parser.add_argument(
        "--recover-elbow",
        action="store_true",
        help="Return axis 13 to the measured reference after a local interruption",
    )
    args = parser.parse_args()
    if not args.apply:
        parser.error("--apply is required to perform the local calibration")

    def interrupt(*_):
        raise KeyboardInterrupt

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station = Station()
    arm = None
    try:
        mac = identity()
        device = port()
        station.ready()
        with (ROOT / "keyboard.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if RECORD.exists():
                raise RuntimeError("已有本车只读腕关节标定记录")
            arm = Arm(device)
            calibration = Calibration(arm, station)
            try:
                axes = calibration.calibrate(args.recover_elbow)
                result = dict(
                    version=1,
                    kind="local_encoder_reference",
                    recorded_at=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    mac=mac,
                    serial=device.name,
                    drive_modes=arm.drive_modes,
                    offsets={i: arm.read(i, 20, 4) for i in calibration.reference},
                    axes=axes,
                    wrist=calibration.wrist_summary(),
                    waypoints=calibration.waypoints,
                    samples=calibration.samples,
                    minimum_voltage=calibration.voltage_min,
                    cartesian_mapping_verified=False,
                    full_grasp_verified=False,
                )
                with RECORD.open("x", encoding="utf-8") as stream:
                    json.dump(result, stream, ensure_ascii=False, indent=2)
                    stream.write("\n")
                emit(
                    "saved",
                    path=str(RECORD),
                    axes=axes,
                    wrist=result["wrist"],
                    samples=result["samples"],
                    minimum_voltage=result["minimum_voltage"],
                    cartesian_mapping_verified=False,
                )
            except BaseException as error:
                calibration.stop_active()
                emit(
                    "stopped",
                    reason=str(error) or type(error).__name__,
                    wrist=calibration.wrist_summary(),
                    waypoints=calibration.waypoints,
                    minimum_voltage=calibration.voltage_min,
                )
                raise
    finally:
        if arm:
            arm.port.closePort()
        station.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
