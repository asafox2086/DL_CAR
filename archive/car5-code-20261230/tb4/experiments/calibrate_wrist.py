"""Measure this TurtleBot's local encoder reference with wrist 14 read-only."""

import argparse
import fcntl
import json
import signal
from statistics import median
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from tb4.arm.controller import Arm, ROOT, Station, identity, port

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
        for axis, (lo, hi) in WINDOWS.items():
            pos = state[axis]["pos"]
        return state

    def write_target(self, axis, goal):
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
        return round(median(settled[-5:]))

    def measure(self, axis, goal):
        self.active = axis
        self.read()
        attempts = [(goal, self.settle(axis, goal))]
        gap = goal - attempts[0][1]
        if abs(gap) > 5:
            # Backlash compensation: command past the goal by the observed gap,
            # clamped to this car's verified window.
            corrected = max(WINDOWS[axis][0], min(WINDOWS[axis][1], goal + gap))
            attempts.append((corrected, self.settle(axis, corrected)))
        actual = attempts[-1][1]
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
            self.measure(13, elbow_home)
            self.reference[13] = self.read()[13]
            self.active = None
        goals = {i: self.reference[i]["goal"] for i in WINDOWS}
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
