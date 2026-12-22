"""One guarded arm joint step + camera snapshot, for interactive reach guiding.
\x20
Usage: python3 arm_step.py <motor> <delta_ticks> <photo_name>
"""

import json
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

from arm_control import Arm, IDS, ROOT, Station, identity, move, port


def report(event, **data):
    print(json.dumps({"event": event, **data}, ensure_ascii=False), flush=True)


def stop(*_):
    raise KeyboardInterrupt


def main():
    motor, delta, photo_name = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
    if motor not in IDS or not -48 <= delta <= 48 or delta == 0:
        raise SystemExit("usage: arm_step.py <motor 11-15> <delta +-1..48> <photo>")
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    identity()
    device = port()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station = Station()
    arm = None
    frames = []
    try:
        station.ready()
        import fcntl

        with (ROOT / "keyboard.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            arm = Arm(device)
            station.verify()
            bounds = {i: (arm.read(i, 52, 4) + 8, arm.read(i, 48, 4) - 8) for i in IDS}
            state = arm.sample(require_torque=True)
            home = state[motor]["pos"]
            target = home + delta
            if not bounds[motor][0] <= target <= bounds[motor][1]:
                raise RuntimeError(f"target {target} outside bounds")
            saved = None
            if motor in (12, 13):
                saved = (arm.read(motor, 108, 4), arm.read(motor, 112, 4))
                if arm.drive_modes[motor] & 4:
                    arm.write(motor, 108, 4, 100)
                    arm.write(motor, 112, 4, 600)
                else:
                    arm.write(motor, 108, 4, 20)
                    arm.write(motor, 112, 4, 160)
            move(arm, station, motor, target, bounds)
            end = time.monotonic() + 5.0
            peak = 0
            actual = arm.sample(require_torque=True)[motor]
            while time.monotonic() < end:
                station.verify()
                row = arm.sample(require_torque=True)[motor]
                peak = max(peak, abs(row["current_ticks"]))
                actual = row
                if abs(row["pos"] - target) <= 5:
                    break
                time.sleep(0.05)
            if saved is not None:
                arm.write(motor, 108, 4, saved[0])
                arm.write(motor, 112, 4, saved[1])
            sub = station.node.create_subscription(
                Image, "/oakd/rgb/preview/image_raw", frames.append, qos_profile_sensor_data
            )
            end = time.monotonic() + 3.0
            while time.monotonic() < end and not frames:
                rclpy.spin_once(station.node, timeout_sec=0.1)
            station.node.destroy_subscription(sub)
            photo = None
            if frames:
                m = frames[-1]
                px = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, : m.width * 3]
                px = px.reshape(m.height, m.width, 3)
                path = f"/tmp/step_{photo_name}.jpg"
                if cv2.imwrite(path, px, [cv2.IMWRITE_JPEG_QUALITY, 90]):
                    photo = path
            report(
                "step_done",
                motor=motor,
                start=home,
                target=target,
                actual=actual["pos"],
                settled=abs(actual["pos"] - target) <= 5,
                peak_current=peak,
                voltage=actual["voltage"],
                photo=photo,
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
