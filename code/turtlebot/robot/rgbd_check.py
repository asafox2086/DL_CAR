#!/usr/bin/env python3
"""Check the OAK streams and save a diagnostic pair on request."""
import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


TOPICS = {
    'rgb': (Image, '/oakd/rgb/preview/image_raw'),
    'rgb_info': (CameraInfo, '/oakd/rgb/preview/camera_info'),
    'depth': (Image, '/oakd/stereo/image_raw'),
    'depth_info': (CameraInfo, '/oakd/stereo/camera_info'),
}


def timestamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


MAX_PAIR_NS = 60_000_000


def closest_pair(frames, now_ns):
    # Discovery of the two image streams can finish at different times.
    # Don't accept a pair buffered before the other subscriptions were ready.
    def fresh(key):
        return [m for m in frames[key] if -400_000_000 < now_ns - timestamp(m) < 1_500_000_000]

    rgb, depth = fresh('rgb'), fresh('depth')
    return min(((abs(timestamp(a) - timestamp(b)), -timestamp(a), a, b)
                for a in rgb for b in depth),
               default=None, key=lambda p: p[:2])


def image_data(msg, dtype, channels=1):
    stride = msg.width * channels * np.dtype(dtype).itemsize
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    pixels = data[:, :stride].copy().view(dtype).reshape(msg.height, msg.width, channels)
    return pixels[:, :, 0] if channels == 1 else pixels


def depth_m(msg):
    endian = '>' if msg.is_bigendian else '<'
    if msg.encoding in ('16UC1', 'mono16'):
        return image_data(msg, endian + 'u2').astype(np.float32) / 1000
    if msg.encoding == '32FC1':
        return image_data(msg, endian + 'f4').astype(np.float32)
    raise ValueError(f'未知深度编码 {msg.encoding}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('tb4_rgbd_check')
    frames = {key: [] for key in TOPICS}

    def receive(key, msg):
        age = (node.get_clock().now().nanoseconds - timestamp(msg)) / 1e9
        if -.4 < age < 1.5 and (not frames[key] or timestamp(frames[key][-1]) != timestamp(msg)):
            if not frames[key]:
                print(f'【收到】{TOPICS[key][1]} {msg.width}×{msg.height} {msg.header.frame_id}', flush=True)
            frames[key].append(msg)
            del frames[key][:-20]

    for key, (kind, topic) in TOPICS.items():
        node.create_subscription(kind, topic, lambda msg, k=key: receive(k, msg), qos_profile_sensor_data)
    try:
        print('【检测】等待新 RGB、深度图和两个相机内参话题。', flush=True)
        deadline = time.monotonic() + 12
        pair = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.12)
            if all(len(v) >= 2 for v in frames.values()):
                pair = closest_pair(frames, node.get_clock().now().nanoseconds)
                if pair is not None and pair[0] <= MAX_PAIR_NS:
                    break
        if not all(len(v) >= 2 for v in frames.values()):
            raise RuntimeError('新数据不足：' + ', '.join(TOPICS[k][1] for k, v in frames.items() if len(v) < 2))
        if pair is None:
            raise RuntimeError('未收到足够新的 RGB 与深度帧')
        delta_ns, _, rgb, depth = pair
        dt_ms = delta_ns / 1e6
        rgb_info = frames['rgb_info'][-1]
        depth_info = frames['depth_info'][-1]
        images = {
            'rgb': (rgb, rgb_info),
            'depth': (depth, depth_info),
        }
        details = {
            key: {'size': [msg.width, msg.height], 'frame': msg.header.frame_id, 'encoding': msg.encoding,
                  'info_size': [info.width, info.height], 'info_frame': info.header.frame_id,
                  'k': list(info.k), 'd': list(info.d), 'stamp_ns': timestamp(msg)}
            for key, (msg, info) in images.items()
        }
        z = depth_m(depth)
        valid = np.isfinite(z) & (z > 0)
        details.update(pair_difference_ms=round(dt_ms, 2), valid_depth=int(valid.sum()),
                       valid_ratio=round(float(valid.mean()), 3))
        if valid.any():
            details['depth_m_p10_p50_p90'] = np.quantile(z[valid], [.1, .5, .9]).round(3).tolist()
        print('【结果】' + json.dumps(details, ensure_ascii=False), flush=True)
        if delta_ns > MAX_PAIR_NS or not valid.any():
            raise RuntimeError('当前帧不同步或深度为空')
        if args.snapshot:
            if rgb.encoding not in ('bgr8', 'rgb8'):
                raise RuntimeError(f'未支持的彩色编码 {rgb.encoding}')
            color = image_data(rgb, np.uint8, 3)
            if rgb.encoding == 'rgb8':
                color = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
            args.snapshot.mkdir(parents=True, exist_ok=True)
            if not cv2.imwrite(str(args.snapshot / 'rgb.jpg'), color):
                raise RuntimeError('彩色图写入失败')
            np.savez_compressed(args.snapshot / 'depth.npz', depth=z)
            (args.snapshot / 'streams.json').write_text(json.dumps(details, indent=2), encoding='utf-8')
            print(f'【完成】诊断数据保存在 {args.snapshot}', flush=True)
        print('【通过】RGB 与深度有实时数据。不同尺寸或内参须先完成像素对应，再用于三维定位。', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError, ValueError) as error:
        print(f'【待处理】{error}', flush=True)
        raise SystemExit(2)
