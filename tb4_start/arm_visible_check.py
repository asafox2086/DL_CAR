"""Visible arm motion check: gripper, waist and elbow sweeps in hardware bounds.
\x20
Operator watches the arm while this runs. Every move goes through
arm_control.move, which guards non-active joints and aborts on any fault.
"""

import fcntl
import json
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from arm_control import Arm, IDS, ROOT, Station, identity, move, port


def report(event, **data):
    print(json.dumps({"event": event, **data}, ensure_ascii=False), flush=True)


def stop(*_):
    raise KeyboardInterrupt


def wait_ready(station):
    end = time.monotonic() + 90
    while time.monotonic() < end:
        try:
            station.ready()
            return
        except RuntimeError:
            time.sleep(2)
    raise RuntimeError("odometry not ready after boot wait")


def settle(arm, station, motor, target, timeout=3.5):
    end = time.monotonic() + timeout
    actual = arm.sample(require_torque=True)[motor]["pos"]
    while time.monotonic() < end:
        station.verify()
        actual = arm.sample(require_torque=True)[motor]["pos"]
        if abs(actual - target) <= 6:
            return actual
        time.sleep(0.05)
    raise RuntimeError(f"{motor} did not settle at {target}, last {actual}")


def gentle_profile(arm, motor):
    saved = (arm.read(motor, 108, 4), arm.read(motor, 112, 4))
    if arm.drive_modes[motor] & 4:
        arm.write(motor, 108, 4, 120)
        arm.write(motor, 112, 4, 900)
    else:
        arm.write(motor, 108, 4, 15)
        arm.write(motor, 112, 4, 120)
    return saved


def main():
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    identity()
    device = port()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station = Station()
    arm = None
    try:
        wait_ready(station)
        with (ROOT / "keyboard.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            arm = Arm(device)
            station.verify()
            state = arm.sample(require_torque=True)
            bounds = {i: (arm.read(i, 52, 4) + 8, arm.read(i, 48, 4) - 8) for i in IDS}
            home = {i: state[i]["pos"] for i in IDS}
            report(
                "start",
                home=home,
                voltage=min(m["voltage"] for m in state.values()),
                bounds={str(k): list(v) for k, v in bounds.items()},
            )
            # (motor, delta ticks). Gripper and waist move at stock profile;
            # elbow/shoulder stay parked while the pack is this low.
            sweeps = [
                (15, 220),
                (15, 0),
                (11, 60),
                (11, -60),
                (11, 0),
                (15, 220),
                (15, 0),
                (11, 60),
                (11, -60),
                (11, 0),
                (15, 220),
                (15, 0),
            ]
            saved_profiles = {}
            for motor, delta in sweeps:
                target = home[motor] + delta
                lo, hi = bounds[motor]
                if not lo <= target <= hi:
                    raise RuntimeError(f"{motor} target {target} outside bounds")
                if motor in (12, 13) and motor not in saved_profiles:
                    saved_profiles[motor] = gentle_profile(arm, motor)
                move(arm, station, motor, target, bounds)
                actual = settle(
                    arm, station, motor, target, timeout=6.0 if motor in (12, 13) else 3.5
                )
                report("moved", motor=motor, target=target, actual=actual)
                time.sleep(0.3)
            for motor, (accel, speed) in saved_profiles.items():
                arm.write(motor, 108, 4, accel)
                arm.write(motor, 112, 4, speed)
            final = arm.sample(require_torque=True)
            report(
                "done",
                positions={i: final[i]["pos"] for i in IDS},
                voltage=min(m["voltage"] for m in final.values()),
            )
    finally:
        if arm:
            arm.port.closePort()
        station.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        report("interrupted")
        raise SystemExit(130)
    except (RuntimeError, OSError, ValueError) as error:
        report("stopped", reason=str(error))
        raise SystemExit(2)
