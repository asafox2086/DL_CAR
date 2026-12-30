#!/usr/bin/env python3
"""Read-only bottle localization using Atlas boxes, synchronized RGB-D and ROS TF."""
from collections import deque
import argparse
import json
import math
import signal
import statistics
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from tb4.hardware.rgbd import TOPICS, depth_m, timestamp


def bottle_point(bbox, rgb, depth, pixels):
    x0, y0, x1, y1 = bbox
    w, h = x1-x0, y1-y0

    def sample(uf, vf):
        u = np.linspace(x0+uf[0]*w, x0+uf[1]*w, 13)
        v = np.linspace(y0+vf[0]*h, y0+vf[1]*h, 19)
        u, v = np.meshgrid(u, v)
        ud = np.rint((u-rgb.k[2])*depth.k[0]/rgb.k[0] + depth.k[2]).astype(int)
        vd = np.rint((v-rgb.k[5])*depth.k[4]/rgb.k[4] + depth.k[5]).astype(int)
        inside = (ud >= 0) & (ud < depth.width) & (vd >= 0) & (vd < depth.height)
        if not inside.any():
            return None
        raster = pixels[vd[inside], ud[inside]]
        valid = np.isfinite(raster) & (raster > .19) & (raster < 3.5)
        if not valid.any():
            return None
        return u[inside][valid], v[inside][valid], raster[valid]

    data = None
    # Primary ROI: lower body. Widen when the bottle is at image edge / very
    # close and the calibrated ROI maps outside the aligned depth image.
    for uf, vf in (((.25,.75),(.55,.90)), ((.05,.95),(.20,.98)), ((0.,1.),(0.,1.))):
        data = sample(uf, vf)
        if data is not None:
            break
    if data is None:
        raise ValueError('瓶身 ROI 没有有效深度')
    us, vs, values = data
    near = np.quantile(values, .25)
    cluster = np.abs(values-near) < .055
    if not cluster.any():
        raise ValueError('瓶身深度没有一致点')
    z = float(np.median(values[cluster]))
    uu = float(np.median(us[cluster]))
    vv = float(np.median(vs[cluster]))
    unit = cv2.undistortPoints(np.array([[[uu, vv]]]), np.array(rgb.k).reshape(3,3), np.array(rgb.d))[0,0]
    return np.array([unit[0]*z, unit[1]*z, z]), int(cluster.sum())


def to_base(transform, point):
    q = transform.rotation
    t = transform.translation
    xyz = np.array([q.x, q.y, q.z])
    return point + 2*np.cross(xyz, np.cross(xyz, point) + q.w*point) + np.array([t.x,t.y,t.z])


def upright_floor_point(bbox, info, camera):
    x0, _, x1, y1 = bbox
    pixel = np.array([[[(x0+x1)/2, float(y1)]]])
    unit = cv2.undistortPoints(pixel, np.array(info.k).reshape(3,3), np.array(info.d))[0,0]
    origin = to_base(camera, np.zeros(3))
    direction = to_base(camera, np.array([unit[0],unit[1],1.]))-origin
    return origin-direction*origin[2]/direction[2]


class BottleObserver:
    def __init__(self, node, tf, require_floor_lidar=False, depth_only=False):
        self.node, self.tf = node, tf
        self.require_floor_lidar = require_floor_lidar
        self.depth_only = depth_only
        self.accept_depth = None
        self.depths = deque(maxlen=10)
        self.scans = deque(maxlen=6)
        self.result = deque(maxlen=8)
        self.atlas_frames = deque(maxlen=2)
        self.intrinsics = {}
        self.subscriptions = []
        self.problem = '等待 Atlas 的实时瓶子识别结果'
        # Use raw subscriptions: rclpy's direct Python conversion of large Image
        # messages intermittently raised "Unable to convert call argument".
        for key in ('rgb_info', 'depth', 'depth_info'):
            kind, topic = TOPICS[key]
            self.subscriptions.append(node.create_subscription(
                kind, topic, lambda data, k=key:self.receive(k,data), qos_profile_sensor_data, raw=True))
        self.subscriptions.append(node.create_subscription(
            String, '/atlas/yolo/detections', self.detection, qos_profile_sensor_data, raw=True))
        self.subscriptions.append(node.create_subscription(
            LaserScan, '/scan', self.scan, qos_profile_sensor_data, raw=True))

    def _decode(self, kind, data):
        if isinstance(data, (bytes, bytearray)):
            return deserialize_message(data, kind)
        return data

    def receive(self, key, data):
        try:
            message = self._decode(TOPICS[key][0], data)
        except Exception as error:
            self.problem = '相机消息转换失败: ' + str(error)
            return
        if key == 'depth':
            self.depths.append(message)
        else:
            self.intrinsics[key] = message

    def scan(self, data):
        try:
            self.scans.append(self._decode(LaserScan, data))
        except Exception as error:
            self.problem = '雷达消息转换失败: ' + str(error)

    def estimate(self, data):
        candidates = [item for item in data['detections']
                      if item['label'] == 'bottle' and item['confidence'] >= .4]
        if not candidates:
            self.problem = '画面中需要一个清楚的瓶子'
            return
        if not self.depths or len(self.intrinsics) != 2:
            self.problem = '等待配对深度与相机内参'
            return
        key = data['source_stamp']
        ns = key['sec']*1_000_000_000 + key['nanosec']
        age = (self.node.get_clock().now().nanoseconds-ns)/1e9
        if self.result and ns <= self.result[-1]['stamp_ns']:
            return
        depth = min(self.depths, key=lambda frame:abs(timestamp(frame)-ns))
        delta = abs(timestamp(depth)-ns)/1e9
        if delta > .20:
            self.problem = '深度配对延迟过大 %.0f ms' % (1000*delta)
            return
        rgb_info = self.intrinsics['rgb_info']
        depth_info = self.intrinsics['depth_info']
        if self.accept_depth is not None:
            camera=self.tf.lookup_transform('base_link',rgb_info.header.frame_id,rclpy.time.Time()).transform
            raster=depth_m(depth)
            matching=[]
            for candidate in candidates:
                try:
                    point,count=bottle_point(candidate['bbox'],rgb_info,depth_info,raster)
                except ValueError:
                    continue
                x,y,z=map(float,to_base(camera,point))
                if .19 < x < 3.5 and abs(y) < 1.5 and -.15 < z < .8 and self.accept_depth(x,y,z):
                    matching.append(dict(x=x,y=y,z=z,stamp_ns=ns,bbox=candidate['bbox'],
                                         valid_points=count,pair_ms=round(1000*delta,1),method='aligned_depth'))
            if not matching:
                self.problem = '目标范围内没有唯一、有效的瓶身深度'
                return
            self.result.append(matching[0])
            return
        # Prefer the full-bottle (large-area) high-confidence box. Atlas often
        # emits a second partial-box hypothesis for the same bottle; taking the
        # first element made the 3D target jump between near/far clusters.
        candidate = max(candidates, key=lambda item: (item['bbox'][2]-item['bbox'][0])*(item['bbox'][3]-item['bbox'][1])*item['confidence'])
        try:
            point, count = bottle_point(candidate['bbox'], rgb_info, depth_info, depth_m(depth))
            camera = self.tf.lookup_transform('base_link', rgb_info.header.frame_id, rclpy.time.Time())
            x, y, z = map(float, to_base(camera.transform, point))
            method = 'aligned_depth'
        except ValueError as error:
            scan = min(self.scans, key=lambda msg:abs(timestamp(msg)-ns))
            floor_camera = self.tf.lookup_transform('base_footprint', rgb_info.header.frame_id,
                                                    rclpy.time.Time()).transform
            floor = upright_floor_point(candidate['bbox'], rgb_info, floor_camera)
            laser = self.tf.lookup_transform('base_footprint', scan.header.frame_id,
                                            rclpy.time.Time()).transform
            color_from_laser = self.tf.lookup_transform(rgb_info.header.frame_id, scan.header.frame_id,
                                                       rclpy.time.Time()).transform
            ranges = np.asarray(scan.ranges)
            beam = np.flatnonzero(np.isfinite(ranges)&(ranges >= scan.range_min)&(ranges <= scan.range_max))
            rs = ranges[beam]
            angles = scan.angle_min + beam*scan.angle_increment
            points = np.column_stack([rs*np.cos(angles), rs*np.sin(angles), np.zeros(len(beam))])
            ground = to_base(laser, points)
            near = (abs(ground[:,0]-floor[0]) <= .24) & (abs(ground[:,1]-floor[1]) <= .11)
            optical = to_base(color_from_laser, points[near])
            visible = optical[:,2] > .20
            projection = cv2.projectPoints(optical[visible], np.zeros(3), np.zeros(3),
                                           np.array(rgb_info.k).reshape(3,3),
                                           np.array(rgb_info.d))[0][:,0,:]
            x0, y0, x1, y1 = candidate['bbox']
            u, v = projection.T
            matches = ground[near][visible][(x0-4 <= u)&(u <= x1+4)&(y0+3 <= v)&(v <= y1-3)]
            floor[:2] = np.median(matches,axis=0)[:2]
            floor_to_base = self.tf.lookup_transform('base_link', 'base_footprint',
                                                     rclpy.time.Time()).transform
            x, y, z = map(float, to_base(floor_to_base, floor))
            count, method = len(matches), 'floor_lidar'
        self.result.append(dict(x=x,y=y,z=z,stamp_ns=ns,bbox=candidate['bbox'],
                                valid_points=count,pair_ms=round(1000*delta,1),method=method))

    def detection(self, data):
        try:
            message = self._decode(String, data)
            payload = json.loads(message.data)
            if payload.get('status') == 'ok':
                stamp=payload['source_stamp']
                ns=stamp['sec']*1_000_000_000+stamp['nanosec']
                age=(self.node.get_clock().now().nanoseconds-ns)/1e9
                if -.2<age<.95 and (not self.atlas_frames or ns>self.atlas_frames[-1]):
                    self.atlas_frames.append(ns)
                before = len(self.result)
                self.estimate(payload)
                if len(self.result) > before:
                    self.problem = ''
                elif not self.problem:
                    self.problem = '瓶子识别到但深度 ROI 未产生有效结果'
            else:
                self.problem = 'Atlas 识别服务未就绪'
        except (AttributeError, KeyError, TypeError, ValueError, IndexError, cv2.error, tf2_ros.TransformException) as exc:
            self.problem = str(exc)

    def confirmed(self, since=0, *, require_depth=False, tolerance=.06):
        now = self.node.get_clock().now().nanoseconds
        cutoff = max(since, now-2_300_000_000)
        data = [row for row in self.result if row['stamp_ns'] > cutoff]
        if len(data) < 2:
            return None
        rows = data[-2:]
        if require_depth and any(row['method'] != 'aligned_depth' for row in rows):
            return None
        centre = {key: float(np.median([row[key] for row in rows])) for key in 'xyz'}
        spread = max(math.dist([row[k] for k in 'xyz'], [centre[k] for k in 'xyz']) for row in rows)
        if spread > tolerance:
            return None
        row = rows[-1]
        return {**row, **centre, 'frames': 2, 'spread_mm': round(1000*spread, 1),
                'frame': 'base_link', 'units': 'm',
                'point_type': 'bottle_surface' if row['method'] == 'aligned_depth' else 'ground_lidar_reference'}

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--strict-depth', action='store_true')
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('tb4_bottle_localize')
    tf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(tf,node)
    observer = BottleObserver(node,tf,depth_only=args.strict_depth)
    try:
        print('【检测】等待 Atlas 瓶子识别、配对深度及相机到底盘的坐标。', flush=True)
        end = time.monotonic() + 15
        next_report = time.monotonic() + 3
        while time.monotonic() < end:
            rclpy.spin_once(node,timeout_sec=.05)
            result = observer.confirmed(require_depth=args.strict_depth,
                                        tolerance=.018 if args.strict_depth else .06)
            if result is not None:
                print('【通过】瓶子相对底盘的三维位置（米） '+json.dumps(result), flush=True)
                return 0
            if time.monotonic() >= next_report:
                print('【进度】'+(observer.problem or f'已取得 {len(observer.result)} 帧，等待连续结果'), flush=True)
                next_report = time.monotonic()+3
        print('【待处理】缺少瓶身定位。'+observer.problem, flush=True)
        return 2
    except KeyboardInterrupt:
        print('【结束】定位检查已退出', flush=True)
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    def interrupt(*_):
        raise KeyboardInterrupt

    for number in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(number,interrupt)
    raise SystemExit(main())
