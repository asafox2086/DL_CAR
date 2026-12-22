"""Autonomous bottle grasp on the real TurtleBot4 (v2).

Locate: Atlas YOLO bottle box if fresh, else red-label HSV box.
Track: background-subtracted dark blob in the bottom band = moving gripper.
Servo: yaw alignment -> descend -> stall=contact -> clamp -> optional lift.

Safety: keyboard lock, base-stationary checks, per-joint current caps,
yaw travel cap, hold-on-fault. Shoulder (12) is never commanded.
"""

import fcntl
import json
import math
import signal
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from arm_control import Arm, IDS, ROOT, Station, identity, move, port
from rgbd_check import TOPICS

CURRENT_CAP = {11: 40, 12: 200, 13: 80, 14: 80, 15: 80}
BAND_Y = 198
BAND_X0, BAND_X1 = 95, 238
GRIPPER_MIN_PX = 12
YAW_TRAVEL_CAP = 500
ALIGN_TOL = 8


def report(event, **data):
    print(json.dumps({"event": event, **data}, ensure_ascii=False), flush=True)


def stop(*_):
    raise KeyboardInterrupt


class Senses:
    def __init__(self, node):
        self.image = None
        self.info = None
        self.atlas = None
        self.atlas_at = 0.0
        self.background = None
        self.node = node
        node.create_subscription(Image, TOPICS["rgb"][1], self.on_rgb, qos_profile_sensor_data)
        node.create_subscription(
            CameraInfo, TOPICS["rgb_info"][1], self.on_info, qos_profile_sensor_data
        )
        node.create_subscription(String, "/atlas/yolo/detections", self.on_atlas, 10)

    def on_rgb(self, msg):
        px = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3]
        self.image = px.reshape(msg.height, msg.width, 3).copy()

    def on_info(self, msg):
        self.info = msg

    def on_atlas(self, msg):
        try:
            frame = json.loads(msg.data)
            if frame.get("status") == "ok" and frame.get("detections") is not None:
                self.atlas = frame
                self.atlas_at = time.monotonic()
        except ValueError:
            pass

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def bottle_box(self):
        if self.atlas is not None and time.monotonic() - self.atlas_at < 2.5:
            best = None
            for item in self.atlas.get("detections", []):
                if item.get("label") == "bottle" and item.get("confidence", 0) >= 0.28:
                    box = item.get("bbox")
                    if isinstance(box, list) and len(box) == 4 and box[2] - box[0] >= 4:
                        if best is None or item["confidence"] > best[0]:
                            best = (item["confidence"], box)
            if best:
                b = best[1]
                return (int(b[0]), int(b[1]), int(b[2]), int(b[3]), "atlas")
        if self.image is None:
            return None
        hsv = cv2.cvtColor(self.image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 110, 80), (12, 255, 255)) | cv2.inRange(
            hsv, (160, 110, 80), (179, 255, 255)
        )
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(contour) < 12:
            return None
        x0, y0, w, h = cv2.boundingRect(contour)
        return (x0, y0, x0 + w, y0 + h, "red_label")

    def learn_background(self):
        if self.image is not None:
            gray = cv2.cvtColor(self.image, cv2.COLOR_BGR2GRAY)
            band = gray[BAND_Y:, BAND_X0:BAND_X1]
            self.background = band < 70

    def gripper_blob(self):
        """Gripper = dark pixels in the bottom band not present at learn time."""
        if self.image is None or self.background is None:
            return None
        gray = cv2.cvtColor(self.image, cv2.COLOR_BGR2GRAY)
        band = gray[BAND_Y:, BAND_X0:BAND_X1]
        fresh = (band < 70) & (~self.background)
        fresh = fresh.astype(np.uint8)
        fresh = cv2.morphologyEx(fresh, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        n, _, stats, cents = cv2.connectedComponentsWithStats(fresh, 8)
        best = None
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area >= GRIPPER_MIN_PX and w >= 4:
                if best is None or area > stats[best][4]:
                    best = i
        if best is None:
            return None
        cx, cy = cents[best]
        return (float(cx + BAND_X0), float(cy + BAND_Y), int(stats[best][4]))


class Gripper:
    def __init__(self, arm, station, senses):
        self.arm = arm
        self.station = station
        self.senses = senses
        self.bounds = {i: (arm.read(i, 52, 4) + 8, arm.read(i, 48, 4) - 8) for i in IDS}
        self.peaks = {}
        self.gentle = {}
        self.yaw0 = arm.sample()[11]["pos"]

    def step(self, motor, delta, settle_timeout=5.0):
        state = self.arm.sample(require_torque=True)
        start = state[motor]["pos"]
        if motor == 11 and abs(start - self.yaw0 + delta) > YAW_TRAVEL_CAP:
            raise RuntimeError("yaw travel cap reached")
        target = start + delta
        lo, hi = self.bounds[motor]
        if not lo <= target <= hi:
            raise RuntimeError(f"{motor} bound stop at {start}")
        if motor not in self.gentle and motor in (13, 14):
            self.gentle[motor] = (self.arm.read(motor, 108, 4), self.arm.read(motor, 112, 4))
            if self.arm.drive_modes[motor] & 4:
                self.arm.write(motor, 108, 4, 100)
                self.arm.write(motor, 112, 4, 600)
            else:
                self.arm.write(motor, 108, 4, 20)
                self.arm.write(motor, 112, 4, 160)
        self.station.verify()
        move(self.arm, self.station, motor, target, self.bounds)
        end = time.monotonic() + settle_timeout
        stalled = True
        while time.monotonic() < end:
            self.station.verify()
            row = self.arm.sample(require_torque=True)[motor]
            self.peaks[motor] = max(self.peaks.get(motor, 0), abs(row["current_ticks"]))
            if self.peaks[motor] > CURRENT_CAP[motor]:
                self.arm.write(motor, 116, 4, row["pos"])
                raise RuntimeError(f"{motor} current {self.peaks[motor]} over cap, holding")
            if abs(row["pos"] - target) <= 5:
                stalled = False
                break
            time.sleep(0.05)
        return self.arm.sample(require_torque=True)[motor]["pos"], stalled

    def photo(self, name):
        if self.senses.image is not None:
            cv2.imwrite(
                f"/tmp/grasp_{name}.jpg", self.senses.image, [cv2.IMWRITE_JPEG_QUALITY, 90]
            )


def main():
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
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
            station.verify()
            node = station.node
            senses = Senses(node)
            tf2_ros.TransformListener(tf2_ros.Buffer(), node)
            senses.spin(2.0)
            senses.learn_background()
            g = Gripper(arm, station, senses)
            box = senses.bottle_box()
            if box is None:
                raise RuntimeError("bottle not detected by Atlas nor red label")
            report("located", bbox=list(box[:4]), source=box[4])

            # Phase 1: unfold until the gripper shows in the bottom band.
            for k in range(10):
                if senses.gripper_blob() is not None:
                    break
                pos, stalled = g.step(13, -24)
                if stalled:
                    report("elbow_stall_unfold", pos=pos)
                    break
                g.step(14, 16)
                senses.spin(0.6)
            blob = senses.gripper_blob()
            if blob is None:
                g.photo("unfold_failed")
                raise RuntimeError("gripper never entered the camera view")
            report("gripper_visible", cx=round(blob[0]), cy=round(blob[1]), px=blob[2])

            # Phase 2: yaw-servo the gripper onto the label column.
            sign = None
            probes = 0
            aligned = False
            for it in range(16):
                box = senses.bottle_box() or box
                blob = senses.gripper_blob()
                if blob is None:
                    report("gripper_lost_align")
                    break
                err = ((box[0] + box[2]) / 2) - blob[0]
                if abs(err) <= ALIGN_TOL:
                    aligned = True
                    break
                if sign is None:
                    before = blob[0]
                    g.step(11, -12)
                    senses.spin(0.8)
                    blob = senses.gripper_blob()
                    if blob is None:
                        report("gripper_lost_probe")
                        break
                    moved = blob[0] - before
                    if abs(moved) < 2:
                        probes += 1
                        if probes > 4:
                            report("gripper_not_tracking")
                            break
                        continue
                    sign = -12 if moved > 0 else 12
                    report("yaw_sign", ticks_for_right=sign)
                    continue
                g.step(11, max(-24, min(24, sign * max(1, int(abs(err) // 18)))))
                senses.spin(0.6)
            g.photo("aligned")
            report(
                "aligned",
                aligned=aligned,
                gripper_cx=round(blob[0]) if blob else None,
                label_cx=round((box[0] + box[2]) / 2),
            )
            if not aligned:
                raise RuntimeError("yaw alignment failed")

            # Phase 3: descend; stall on 13 while commanding deeper = contact.
            contact = False
            for it in range(18):
                box = senses.bottle_box() or box
                blob = senses.gripper_blob()
                if blob is None:
                    break
                # keep yaw tight during descend
                err = ((box[0] + box[2]) / 2) - blob[0]
                if abs(err) > ALIGN_TOL + 6 and sign is not None:
                    g.step(11, max(-12, min(12, sign * 2)))
                    senses.spin(0.5)
                    continue
                over_label = blob[1] > box[3] - 16
                pos, stalled = g.step(13, -8 if over_label else -14, settle_timeout=4.0)
                if stalled:
                    contact = True
                    report("contact_stall", pos=pos, iteration=it)
                    break
                if not over_label:
                    pos14, stalled14 = g.step(14, 10, settle_timeout=4.0)
                    if stalled14:
                        contact = True
                        report("contact_stall_wrist", pos=pos14, iteration=it)
                        break
                senses.spin(0.5)
            g.photo("contact_zone")
            if not contact:
                raise RuntimeError("no contact detected within descend budget")

            # Phase 4: clamp. Probe both directions; clamp = moves then stalls with current.
            clamped = None
            for direction in (1, -1):
                start = arm.sample()[15]["pos"]
                target = start + direction * 170
                lo, hi = g.bounds[15]
                target = max(lo, min(hi, target))
                move(arm, station, 15, target, g.bounds)
                peak = 0
                end = time.monotonic() + 4.0
                while time.monotonic() < end:
                    station.verify()
                    row = arm.sample(require_torque=True)[15]
                    peak = max(peak, abs(row["current_ticks"]))
                    if abs(row["pos"] - target) <= 6:
                        break
                    time.sleep(0.05)
                row = arm.sample(require_torque=True)[15]
                moved = abs(row["pos"] - start)
                report(
                    "clamp_probe", direction=direction, moved=moved, peak=peak, pos=row["pos"]
                )
                if moved > 20 and abs(row["pos"] - target) > 8 and peak >= 22:
                    clamped = row["pos"]
                    break
                move(arm, station, 15, start, g.bounds)
                end = time.monotonic() + 3.0
                while time.monotonic() < end:
                    if abs(arm.sample(require_torque=True)[15]["pos"] - start) <= 6:
                        break
                    time.sleep(0.05)
            if clamped is None:
                g.photo("clamp_failed")
                raise RuntimeError("no clamp feedback in either direction")
            g.photo("clamped")
            report("clamped", pos=clamped)

            # Phase 5: small lift if possible.
            try:
                pos, stalled = g.step(13, 24, settle_timeout=4.0)
                report("lift_elbow", pos=pos, stalled=stalled)
            except RuntimeError as exc:
                report("lift_skipped", reason=str(exc))
            row = arm.sample()[15]
            report(
                "done_grasp", gripper=row["pos"], current=row["current_ticks"], peaks=g.peaks
            )
    finally:
        if arm:
            try:
                state = arm.sample()
                for i in IDS:
                    if state[i]["torque"] and not state[i]["error"]:
                        arm.write(i, 116, 4, state[i]["pos"])
            except RuntimeError:
                pass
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
