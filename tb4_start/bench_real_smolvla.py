"""Observe or evaluate the real-domain policy within the demonstrated arm envelope."""

import argparse
import base64
import fcntl
import json
from pathlib import Path
import signal
import time
from urllib.request import Request, urlopen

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


def localize(camera, image, *, lifted=False):
    anchor_x, anchor_y = camera.origin
    y0 = anchor_y - (61 if lifted else 22)
    x0 = anchor_x - 30
    _, score, _, (x, y) = cv2.minMaxLoc(
        cv2.matchTemplate(
            image[y0:249, x0 : anchor_x + 75],
            camera.template,
            cv2.TM_CCOEFF_NORMED,
        )
    )
    x, y = x + x0, y + y0
    if score < (0.55 if lifted else 0.64):
        raise ValueError(f"瓶身复核未通过，标签 {(x, y)} 匹配 {score:.3f}")
    if abs(x - anchor_x) > 16 or (not lifted and not anchor_y - 14 <= y <= anchor_y + 10):
        raise ValueError(f"瓶身标签 {(x, y)} 超出本次可测范围")
    return (x, y, float(score))


def visible(camera, *, count=1, lifted=False):
    for _ in range(4):
        try:
            frames = camera.frames(count=count)
            return frames, [localize(camera, frame, lifted=lifted) for frame in frames]
        except ValueError as error:
            reason = error
            time.sleep(0.4)
    raise RuntimeError(str(reason))


def infer(image, ticks, cfg, url, seed):
    hover = np.asarray(cfg.get("model_encoder_reference", cfg["hover"])[:4])
    scale = 4096 / (2 * np.pi)
    jaw_min = cfg["jaw_trial_target"]
    jaw_width = cfg["hover"][4] - jaw_min
    gap = (ticks[4] - jaw_min) / jaw_width
    state = [*((ticks[:4] - hover) / scale).tolist(), float(gap), float(gap)]
    ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        raise RuntimeError("没有取得模型的 RGB 图像")
    packet = json.dumps({"rgb": base64.b64encode(jpeg).decode(), "state": state, "seed": seed})
    request = Request(url, data=packet.encode(), headers={"Content-Type": "application/json"})
    with urlopen(request, timeout=4.0) as response:
        reply = np.asarray(json.loads(response.read(20_000))["actions"], dtype=np.float64)
    if reply.shape != (6, 6) or not np.isfinite(reply).all():
        raise ValueError("模型动作格式不匹配")
    raw = np.column_stack(
        (reply[:, :4] * scale + hover, reply[:, 4:].mean(axis=1) * jaw_width + jaw_min)
    )
    return np.rint(raw).astype(int)


def candidate(ticks, actions, cfg):
    target = np.rint(np.median(actions, axis=0)).astype(int)
    hover = cfg["hover"]
    axis11, _, elbow, wrist, jaw = ticks
    align = cfg["aligned_wrist"]
    # Pan is already close to its firmware upper stop. Give the policy only
    # the small high-pose portion of pan travel witnessed in the demonstration.
    pan_goal = min(4087, hover[0] + 3, max(hover[0] - 12, target[0]))
    if elbow >= 1950 and jaw >= hover[4] - 14 and abs(pan_goal - axis11) > 9:
        return 11, int(pan_goal), "模型调整底座朝向"
    if jaw >= hover[4] - 14:
        wrist_goal = min(align + 10, max(hover[3] - 6, target[3]))
        if abs(wrist_goal - wrist) > 10 and (elbow > 1840 or wrist_goal >= align - 25):
            return 14, int(np.clip(wrist_goal, wrist - 22, wrist + 22)), "模型调整腕部"
        lower = cfg["jaw_plane_elbow"] - 4 if wrist >= align - 25 else 1920
        elbow_goal = min(hover[2] + 10, max(lower, target[2]))
        if abs(elbow_goal - elbow) > 10:
            return 13, int(np.clip(elbow_goal, elbow - 30, elbow + 30)), "模型调整伸臂"
    if elbow <= cfg["jaw_plane_elbow"] + 22 and wrist >= align - 25:
        jaw_goal = max(cfg["jaw_trial_target"], int(np.min(actions[:4, 4])))
        if jaw_goal < jaw - 8:
            return 15, int(max(jaw - 30, jaw_goal)), "模型合爪"
    return None


def reset_hover(replay, cfg):
    hover = cfg["hover"]
    replay.move("抬回高位", 13, hover[2])
    replay.move("腕部回正", 14, hover[3])
    replay.move("底座回到试验起点", 11, hover[0])
    replay.move("张开夹爪", 15, hover[4])


def execute(replay, camera, cfg, endpoint, output, *, probe=False):
    start = positions(replay.sample())
    if not near(start, cfg["hover"]):
        raise RuntimeError("机械臂未停在已确认的开爪高位")
    initial_frames, initial_labels = visible(camera, count=3)
    initial = initial_frames[-1]
    reference_xy = initial_labels[-1][:2]
    cv2.imwrite(str(output / "before.jpg"), initial)
    emit("【新试次】", label_xy=reference_xy, observation_only=probe)
    stagnation = 0
    began = time.monotonic()
    grip_elbow = None
    with (output / "commands.jsonl").open("w", encoding="utf-8") as log:
        for step in range(1 if probe else 48):
            if time.monotonic() - began > 110:
                break
            frames, labels = visible(camera)
            frame, xy = frames[0], labels[0][:2]
            if max(abs(x - y) for x, y in zip(xy, reference_xy)) > 7:
                raise RuntimeError("试次进行中瓶身偏离起点")
            actual = np.asarray(positions(replay.sample()))
            actions = infer(frame, actual, cfg, endpoint, seed=1214)
            command = candidate(actual, actions, cfg)
            log.write(
                json.dumps(
                    {
                        "step": step,
                        "actual": actual.tolist(),
                        "actions": actions.tolist(),
                        "issued_goal": None if probe else command,
                        "label_xy": xy,
                    }
                )
                + "\n"
            )
            log.flush()
            if probe:
                emit("【模型只读预检】", proposed=command, actual=actual.tolist())
                return {"result": "probe", "label_xy": reference_xy}
            if command is None:
                stagnation += 1
                if stagnation >= 5:
                    break
                continue
            stagnation = 0
            motor, goal, name = command
            if motor == 15 and replay.jaw_current is None:
                replay.set_grip_current()
            replay.move(name, motor, goal, clamp=motor == 15)
            if replay.contact is not None:
                grip_elbow = positions(replay.sample())[2]
                break

    if grip_elbow is None:
        replay.move("退回时张开夹爪", 15, cfg["hover"][4])
        reset_hover(replay, cfg)
        return {
            "result": "no_grip",
            "label_xy": reference_xy,
            "elapsed_s": round(time.monotonic() - began, 1),
        }

    # As with replay, use a common bounded lift to verify the achieved grip.
    replay.move("统一验证抬升", 13, cfg["lift_elbow"])
    final, measured = visible(camera, count=3, lifted=True)
    if any(abs(x - reference_xy[0]) > 8 or reference_xy[1] - y < 22 for x, y, _ in measured):
        raise RuntimeError("夹持后未确认瓶身随夹爪上移")
    cv2.imwrite(str(output / "lift.jpg"), final[-1])
    result = {
        "result": "success",
        "label_xy": reference_xy,
        "lifted_label_xy": [list(p[:2]) for p in measured],
        "elapsed_s": round(time.monotonic() - began, 1),
        "minimum_voltage": replay.minimum_voltage,
    }
    (output / "result.json").write_text(json.dumps(result, indent=2))
    emit("【SmolVLA 实抓通过】", **result)
    replay.move("沿验证路径放下", 13, grip_elbow)
    _, grounded = visible(camera, count=3)
    if any(max(abs(x - reference_xy[0]), abs(y - reference_xy[1])) > 6 for x, y, _ in grounded):
        raise RuntimeError("没有确认瓶子回到该试次的地面高度")
    replay.move("瓶子放稳后张开", 15, cfg["hover"][4])
    replay.contact = None
    reset_hover(replay, cfg)
    return {**result, "returned_to_hover": True}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("plan", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--probe", action="store_true")
    p.add_argument("--recover-open", action="store_true")
    args = p.parse_args()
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
                raise RuntimeError("机械臂身份和标定不匹配")
            camera = Camera(
                station,
                args.plan.with_name("reference.jpg"),
                cfg.get("image_origin", (167, 198)),
            )
            replay = Replay(arm, station)
            if args.recover_open:
                state = replay.sample()
                current = positions(state)
                hover = cfg["hover"]
                if (
                    not near(current[:2], hover[:2])
                    or not cfg["release_low_elbow"] - 8 <= current[2] <= hover[2] + 12
                    or not hover[3] - 12 <= current[3] <= cfg["aligned_wrist"] + 12
                    or not 2800 <= current[4] <= hover[4] + 12
                    or abs(state[15]["current_ticks"]) > 12
                ):
                    raise RuntimeError("无法确认当前处于录制过的开爪接近区")
                visible(camera, count=3)
                replay.move("先张开夹爪", 15, hover[4])
                reset_hover(replay, cfg)
                result = {"result": "recovered", "state": positions(replay.sample())}
            else:
                result = execute(
                    replay,
                    camera,
                    cfg,
                    "http://127.0.0.1:19072/predict",
                    args.output,
                    probe=args.probe,
                )
            (args.output / "result.json").write_text(json.dumps(result, indent=2))
            completed = True
            emit("【试次结果】", **result)
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        emit("【试次停止】", reason=str(error))
        result_file = args.output / "result.json"
        if not result_file.exists():
            result_file.write_text(
                json.dumps({"result": "stopped", "reason": str(error)}, ensure_ascii=False)
            )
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
