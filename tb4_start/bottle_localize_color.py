"""Locate the red-labelled bottle with the OAK-D RGB preview + depth (no Atlas).
\x20
Prints the bottle position in base_link as JSON, then exits.
"""

import json
import math
import sys
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from rgbd_check import TOPICS, depth_m, timestamp
from bottle_localize import to_base


def collect(node, bags, timeout=8.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if all(bags.values()):
            return
    missing = [k for k, v in bags.items() if not v]
    raise RuntimeError("topic timeout: " + ",".join(missing))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("bottle_localize_color")
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    bags = {"rgb": [], "rgb_info": [], "depth": [], "depth_info": []}
    for key, (kind, topic) in TOPICS.items():
        node.create_subscription(
            kind, topic, lambda m, k=key: bags[k].append(m), qos_profile_sensor_data
        )
    try:
        collect(node, bags)
        rgb_msg = bags["rgb"][-1]
        depth_msg = min(bags["depth"], key=lambda m: abs(timestamp(m) - timestamp(rgb_msg)))
        rgb_info = bags["rgb_info"][-1]
        depth_info = bags["depth_info"][-1]
        img = (
            np.frombuffer(rgb_msg.data, np.uint8)
            .reshape(rgb_msg.height, rgb_msg.step)[:, : rgb_msg.width * 3]
            .reshape(rgb_msg.height, rgb_msg.width, 3)
        )
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 110, 80), (12, 255, 255)) | cv2.inRange(
            hsv, (160, 110, 80), (179, 255, 255)
        )
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            cv2.imwrite("/tmp/color_none.jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])
            raise RuntimeError("no red label found (photo saved /tmp/color_none.jpg)")
        contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(contour)
        if area < 12:
            cv2.imwrite("/tmp/color_none.jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])
            raise RuntimeError(
                f"red region too small: {area:.0f}px (photo /tmp/color_none.jpg)"
            )
        x0, y0, w, h = cv2.boundingRect(contour)
        bbox = [x0, y0, x0 + w, y0 + h]
        raster = depth_m(depth_msg)
        # Sample the middle band of the label box, matching preview->depth pixels
        # the same calibrated way as bottle_localize.bottle_point.
        u = np.linspace(x0 + 0.1 * w, x0 + w - 0.1 * w, 13)
        v = np.linspace(y0, y0 + h, 11)
        u, v = np.meshgrid(u, v)
        ud = np.rint(
            (u - rgb_info.k[2]) * depth_info.k[0] / rgb_info.k[0] + depth_info.k[2]
        ).astype(int)
        vd = np.rint(
            (v - rgb_info.k[5]) * depth_info.k[4] / rgb_info.k[4] + depth_info.k[5]
        ).astype(int)
        inside = (ud >= 0) & (ud < depth_msg.width) & (vd >= 0) & (vd < depth_msg.height)
        vals = raster[vd[inside], ud[inside]]
        valid = np.isfinite(vals) & (vals > 0.12) & (vals < 1.8)
        if valid.sum() < 4:
            finite = vals[np.isfinite(vals)]
            diag = dict(
                in_bounds=int(inside.sum()),
                finite=int(finite.size),
                nearest_mm=int(finite.min() * 1000) if finite.size else -1,
            )
            cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (0, 255, 0), 2)
            cv2.imwrite("/tmp/color_nodepth.jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])
            raise RuntimeError(
                f"not enough valid depth on the label: {diag} (photo /tmp/color_nodepth.jpg)"
            )
        near = np.quantile(vals[valid], 0.3)
        keep = np.abs(vals[valid] - near) < 0.06
        if keep.sum() < 3:
            raise RuntimeError("depth on the label is too mixed")
        z = float(np.median(vals[valid][keep]))
        uu = float(np.median(u[inside][valid][keep]))
        vv = float(np.median(v[inside][valid][keep]))
        unit = cv2.undistortPoints(
            np.array([[[uu, vv]]]), np.array(rgb_info.k).reshape(3, 3), np.array(rgb_info.d)
        )[0, 0]
        point_cam = np.array([unit[0] * z, unit[1] * z, z])
        time.sleep(0.5)
        e = None
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                camera = buffer.lookup_transform(
                    "base_link", rgb_info.header.frame_id, rclpy.time.Time()
                )
                break
            except tf2_ros.TransformException as exc:
                e = exc
        else:
            raise RuntimeError(f"tf base_link->camera failed: {e}")
        x, y, z_base = map(float, to_base(camera.transform, point_cam))
        debug = img.copy()
        cv2.rectangle(debug, (x0, y0), (x0 + w, y0 + h), (0, 255, 0), 2)
        cv2.imwrite("/tmp/color_bottle.jpg", debug, [cv2.IMWRITE_JPEG_QUALITY, 88])
        print(
            json.dumps(
                dict(
                    x=round(x, 3),
                    y=round(y, 3),
                    z=round(z_base, 3),
                    distance_m=round(math.hypot(x, y), 3),
                    bearing_deg=round(math.degrees(math.atan2(y, x)), 1),
                    bbox=bbox,
                    area_px=round(area),
                    depth_points=int(keep.sum()),
                    frame="base_link",
                    photo="/tmp/color_bottle.jpg",
                ),
                ensure_ascii=False,
            ),
            flush=True,
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (RuntimeError, OSError, ValueError) as error:
        print("stopped:", error, flush=True)
        raise SystemExit(2)
