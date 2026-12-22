"""Measure a small, supervised pan correction at the open-jaw hover pose."""

import argparse
import fcntl
import json
from pathlib import Path
import signal

import cv2
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from demo_pick import (
    Arm,
    Camera,
    IDS,
    ROOT,
    Replay,
    Station,
    emit,
    identity,
    near,
    port,
    positions,
)


def track_gripper(before, after):
    area = before[53:104, 143:184]
    target = after[33:124, 107:221]
    _, score, _, (x, y) = cv2.minMaxLoc(cv2.matchTemplate(target, area, cv2.TM_CCOEFF_NORMED))
    return [x + 107 - 143, y + 33 - 53, float(score)]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("plan", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("delta", type=int)
    args = p.parse_args()
    if not 0 < abs(args.delta) <= 24:
        p.error("一次最多调整 24 个刻度")
    cfg = json.loads(args.plan.read_bytes())
    args.output.mkdir(parents=True, exist_ok=False)
    identity()
    device = port()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    station = Station()
    arm = None
    replay = None
    completed = False

    def interrupt(*_):
        raise KeyboardInterrupt

    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, interrupt)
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
            if binding != cfg["binding"]:
                raise RuntimeError("机械臂身份和示范标定不匹配")
            replay = Replay(arm, station)
            before = positions(replay.sample())
            if not near(before[1:], cfg["hover"][1:]) or abs(before[0] - cfg["hover"][0]) > 100:
                raise RuntimeError("底座调整只允许在录制的开爪高位进行")
            target = before[0] + args.delta
            if abs(target - cfg["hover"][0]) > 100:
                raise RuntimeError("超出本次高位底座测试范围")
            camera = Camera(station, args.plan.with_name("reference.jpg"))
            before_img = camera.frames()[-1]
            cv2.imwrite(str(args.output / "before.jpg"), before_img)
            replay.move("开爪高位调整底座", 11, target)
            after_img = camera.frames()[-1]
            cv2.imwrite(str(args.output / "after.jpg"), after_img)
            after = positions(replay.sample())
            dx, dy, score = track_gripper(before_img, after_img)
            result = {
                "before": before,
                "after": after,
                "tip_dx_pixels": dx,
                "tip_dy_pixels": dy,
                "image_match": score,
            }
            (args.output / "alignment.json").write_text(json.dumps(result, indent=2) + "\n")
            emit("【底座调整记录】", **result)
            completed = True
    except (RuntimeError, OSError, ValueError) as error:
        emit("【底座调整停止】", reason=str(error))
        raise SystemExit(2) from None
    finally:
        if replay:
            replay.finish(success=completed)
        if arm:
            arm.port.closePort()
        station.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
