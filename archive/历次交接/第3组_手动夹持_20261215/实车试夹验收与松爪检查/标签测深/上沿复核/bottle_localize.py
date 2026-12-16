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
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from rgbd_check import TOPICS, depth_m, timestamp


def depth_pixels(u, v, rgb, depth):
    """Project RGB samples into the aligned depth camera's pixel model."""
    if not rgb.header.frame_id or rgb.header.frame_id != depth.header.frame_id:
        raise ValueError('两路图像尚未对齐到同一光学坐标')
    for info in (rgb, depth):
        if not np.isfinite(info.k).all() or min(info.k[0], info.k[4]) <= 0 or not np.isfinite(info.d).all():
            raise ValueError('相机内参无效')
    if (rgb.distortion_model == depth.distortion_model and len(rgb.d) == len(depth.d)
            and np.allclose(rgb.d, depth.d, atol=1e-5)):
        return ((u-rgb.k[2])*depth.k[0]/rgb.k[0] + depth.k[2],
                (v-rgb.k[5])*depth.k[4]/rgb.k[4] + depth.k[5])
    # The OAK preview is distorted, while its aligned depth image is rectified.
    # Only accept the calibrated pinhole case, with no inter-camera rotation.
    for info in (rgb, depth):
        if (info.distortion_model not in ('plumb_bob', 'rational_polynomial')
                or len(info.d) not in (4, 5, 8)
                or not np.allclose(np.asarray(info.r).reshape(3, 3), np.eye(3), atol=1e-6)):
            raise ValueError('当前相机模型或校正旋转不支持像素转换')
    if np.any(depth.d):
        raise ValueError('深度图尚未去畸变')
    samples = np.stack((u, v), axis=-1).reshape(-1, 1, 2)
    mapped = cv2.undistortPoints(samples, np.asarray(rgb.k).reshape(3, 3), np.asarray(rgb.d),
                                 P=np.asarray(depth.k).reshape(3, 3)).reshape(*u.shape, 2)
    if not np.isfinite(mapped).all():
        raise ValueError('去畸变后的深度采样位置无效')
    return mapped[..., 0], mapped[..., 1]


def bottle_point(bbox, rgb, depth, pixels, *, label_band=False):
    x0, y0, x1, y1 = bbox
    if not all(math.isfinite(v) for v in bbox) or not (0 <= x0 < x1 <= rgb.width and 0 <= y0 < y1 <= rgb.height):
        raise ValueError('识别框超出图像')
    # The preview and aligned depth can use different crops and resolutions.
    # Match their calibrated normalized image coordinates, not pixel indices.
    w, h = x1-x0, y1-y0
    # The top edge of this bottle's printed wrap crosses the middle of
    # the close-up box. The clear shoulder often returns the wall behind it.
    # At the release pose the gripper and deck clip both ends of the
    # detection. The printed wrap is slightly lower in this shorter box.
    clipped = (label_band and (rgb.width,rgb.height)==(640,480)
               and 90 <= w <= 110 and 220 <= h < 250 and 2.0 <= h/w <= 2.8
               and y0 >= 195 and y1 >= 435)
    band = clipped or (label_band and w >= 90 and h >= 250 and 2.3 <= h/w <= 3.8)
    if band:
        u = np.linspace(x0+.25*w, x1-.25*w, 45)
        low,high = (.50,.58) if clipped else (.48,.55)
        v = np.linspace(y0+low*h, y0+high*h, 21)
    else:
        u = np.linspace(x0+.25*w, x1-.25*w, 13)
        v = np.linspace(y0+.2*h, y0+.61*h, 19)
    u, v = np.meshgrid(u, v)
    x_depth, y_depth = depth_pixels(u, v, rgb, depth)
    ud = np.rint(x_depth).astype(int)
    vd = np.rint(y_depth).astype(int)
    inside = (ud >= 0) & (ud < depth.width) & (vd >= 0) & (vd < depth.height)
    if inside.sum() < .45*inside.size:
        raise ValueError('瓶身大部分不在可测深度范围')
    raster = pixels[vd[inside], ud[inside]]
    valid = np.isfinite(raster) & (raster > .19) & (raster < 3.5)
    if valid.sum() < 28:
        raise ValueError('瓶身有效深度点不足')
    values = raster[valid]
    near = np.quantile(values, .25)
    cluster = np.abs(values-near) < .055
    if cluster.sum() < max(24, .32*len(values)):
        raise ValueError('框内深度混杂，不能确认瓶身')
    if band:
        # Avoid accepting one speck, duplicated samples, or a single scan line.
        xy = np.column_stack((ud[inside][valid][cluster], vd[inside][valid][cluster]))
        if (len(np.unique(xy, axis=0)) < 64 or np.ptp(xy[:,0]) < 16
                or len(np.unique(xy[:,1])) < 3):
            raise ValueError('标签区域有效深度分布不足')
    z = float(np.median(values[cluster]))
    uu = float(np.median(u[inside][valid][cluster]))
    vv = float(np.median(v[inside][valid][cluster]))
    unit = cv2.undistortPoints(np.array([[[uu, vv]]]), np.array(rgb.k).reshape(3,3), np.array(rgb.d))[0,0]
    return np.array([unit[0]*z, unit[1]*z, z]), int(cluster.sum())


def upper_label_point(bbox,rgb,depth,pixels):
    """Measure the printed top seam on both sides of one full, close bottle."""
    x0,y0,x1,y1=bbox
    w,h=x1-x0,y1-y0
    if not ((rgb.width,rgb.height)==(640,480) and 0<=x0<x1<=640
            and 190<=y0<y1<=480 and y1>=460 and 90<=w<=115 and 250<=h<=290):
        raise ValueError('上沿测深需要完整近距瓶身')
    u,v=np.meshgrid(np.arange(np.ceil(x0+.15*w),np.floor(x1-.15*w)+1),
                    np.arange(np.ceil(y0+.415*h),np.floor(y0+.478*h)+1))
    x,y=depth_pixels(u,v,rgb,depth)
    x,y=np.rint(x).astype(int),np.rint(y).astype(int)
    if not ((x>=0)&(y>=0)&(x<depth.width)&(y<depth.height)).all():
        raise ValueError('标签上沿超出深度范围')
    _,idx=np.unique(np.stack([y.ravel(),x.ravel()],axis=1),axis=0,return_index=True)
    uu,vv=u.ravel()[idx],v.ravel()[idx]
    xx,yy=x.ravel()[idx],y.ravel()[idx]
    z=pixels[yy,xx]
    good=np.isfinite(z)&(z>.19)&(z<3.5)
    if good.sum()<160:
        raise ValueError('标签上沿深度不足')
    median=np.median(z[good])
    keep=good&(np.abs(z-median)<.012)
    if keep.sum()<max(160,.60*good.sum()):
        raise ValueError('标签上沿深度混杂')
    halves=[]
    for side in (uu<(x0+x1)/2,uu>=(x0+x1)/2):
        m=keep&side
        if m.sum()<64 or np.ptp(xx[m])<16 or len(np.unique(yy[m]))<3:
            raise ValueError('上沿左右深度分布不足')
        halves.append([np.median(k[m]) for k in (uu,vv,z)])
    left,right=halves
    if abs(left[2]-right[2])>=.009 or right[0]-left[0]<.28*w or abs(left[1]-right[1])>12:
        raise ValueError('标签上沿左右测深不一致')
    a,b,d=np.mean(halves,axis=0)
    ray=cv2.undistortPoints(np.array([[[a,b]]]),np.asarray(rgb.k).reshape(3,3),np.asarray(rgb.d))[0,0]
    return np.r_[ray,1.]*d,int(keep.sum())


def paired_label_point(bbox,rgb,depth,pixels):
    """Two independent horizontal printed edges on the full-height close bottle.
    Return a surface estimate at the upper edge. Never use the taught XYZ to
    select pixels, and reject ambiguity, single-line and duplicate support.
    """
    x0,y0,x1,y1=bbox
    w,h=x1-x0,y1-y0
    if not ((rgb.width,rgb.height)==(640,480) and 0<=x0<x1<=640
            and 190<=y0<y1<=480 and y1>=460 and 90<=w<=115 and 250<=h<=290):
        raise ValueError('两条标签边缘未完整入镜')
    def bands(top,bottom,margin):
        u,v=np.meshgrid(np.arange(int(x0+w*margin),int(x1-w*margin),dtype=float),
                        np.arange(int(y0+h*top),int(y0+h*bottom),dtype=float))
        x,y=depth_pixels(u,v,rgb,depth)
        x,y=np.rint(x).astype(int),np.rint(y).astype(int)
        inside=(x>=0)&(y>=0)&(x<depth.width)&(y<depth.height)
        z=np.zeros_like(u)
        z[inside]=pixels[y[inside],x[inside]]
        valid=inside&np.isfinite(z)&(z>.19)&(z<3.5)
        # Include all significant modes, regardless of range. Components
        # must be spatially connected as well as coherent in depth.
        levels,counts=np.unique(np.rint(z[valid]*1000),return_counts=True)
        found=[]
        for level in levels[counts>=16]:
            mask=valid&(np.abs(z-level/1000)<.009)
            n,labels,stats,_=cv2.connectedComponentsWithStats(mask.astype(np.uint8),8)
            for i in range(1,n):
                if stats[i,4]<64:continue
                m=labels==i
                xy,idx=np.unique(np.stack((x[m],y[m]),axis=1),axis=0,return_index=True)
                if len(xy)<64 or np.ptp(xy[:,0])<16 or len(np.unique(xy[:,1]))<3:continue
                if m.sum()<.5*valid[m.any(axis=1)].sum():continue
                a,b,d=(float(np.median(arr[m][idx])) for arr in (u,v,z))
                if not any(abs(d-q[2])<.009 and abs(a-q[0])<8 for q in found):
                    found.append((a,b,d,len(xy)))
        return found
    upper=bands(.43,.51,.10)
    lower=bands(.78,.85,.23)
    matches=[(a,b) for a in upper for b in lower if abs(a[2]-b[2])<.009
             and abs(a[0]-b[0])<=.32*w and .27*h<b[1]-a[1]<.41*h]
    if len(matches)!=1:
        raise ValueError('上下标签有效深度不一致或分布不足')
    a,b=matches[0]
    # Equal horizontal weight for the two independently measured patches.
    uv=np.array([[[(a[0]+b[0])/2,a[1]]]],dtype=float)
    ray=cv2.undistortPoints(uv,np.asarray(rgb.k).reshape(3,3),np.asarray(rgb.d))[0,0]
    return np.r_[ray,1.] * ((a[2]+b[2])/2),a[3]+b[3]


def to_base(transform, point):
    q = transform.rotation
    t = transform.translation
    xyz = np.array([q.x, q.y, q.z])
    return point + 2*np.cross(xyz, np.cross(xyz, point) + q.w*point) + np.array([t.x,t.y,t.z])


def upright_floor_point(bbox, info, camera):
    x0, _, x1, y1 = bbox
    if not 1 < x0 < x1 < info.width-1 or not info.height*.48 < y1 < info.height-6:
        raise ValueError('瓶底在画面外，不能用瓶底与地面定位')
    pixel = np.array([[[(x0+x1)/2, float(y1)]]])
    unit = cv2.undistortPoints(pixel, np.array(info.k).reshape(3,3), np.array(info.d))[0,0]
    origin = to_base(camera, np.zeros(3))
    direction = to_base(camera, np.array([unit[0],unit[1],1.]))-origin
    if direction[2] >= -.045 or not .10 < origin[2] < .4:
        raise ValueError('相机与地面的角度不足以估计瓶底位置')
    return origin-direction*origin[2]/direction[2]


class BottleObserver:
    def __init__(self, node, tf, require_floor_lidar=False, depth_only=False):
        self.node, self.tf = node, tf
        self.require_floor_lidar = require_floor_lidar
        self.depth_only = depth_only
        self.accept_depth = None
        self.label_band = False
        self.placed_bottle = False
        self.depths = deque(maxlen=10)
        self.scans = deque(maxlen=6)
        self.result = deque(maxlen=8)
        self.atlas_frames = deque(maxlen=2)
        self.intrinsics = {}
        self.subscriptions = []
        self.problem = '等待 Atlas 的实时瓶子识别结果'
        for key in ('rgb_info', 'depth', 'depth_info'):
            kind, topic = TOPICS[key]
            self.subscriptions.append(node.create_subscription(
                kind, topic, lambda msg, k=key:self.receive(k,msg), qos_profile_sensor_data))
        self.subscriptions.append(node.create_subscription(
            String, '/atlas/yolo/detections', self.detection, qos_profile_sensor_data))
        self.subscriptions.append(node.create_subscription(LaserScan, '/scan', self.scans.append, qos_profile_sensor_data))

    def receive(self, key, message):
        if key == 'depth':
            self.depths.append(message)
        else:
            self.intrinsics[key] = message

    def estimate(self, data):
        candidates = [item for item in data['detections']
                      if item['label'] == 'bottle' and item['confidence'] >= .4]
        if not candidates or len(candidates) != 1 and self.accept_depth is None:
            raise ValueError('画面中需要一个清楚的瓶子')
        key = data['source_stamp']
        ns = key['sec']*1_000_000_000 + key['nanosec']
        age = (self.node.get_clock().now().nanoseconds-ns)/1e9
        if not -.2 < age < .95:
            raise ValueError('Atlas 图像时间已过期')
        if self.result and ns <= self.result[-1]['stamp_ns']:
            return
        if not self.depths or len(self.intrinsics) != 2:
            raise ValueError('等待配对深度与相机内参')
        depth = min(self.depths, key=lambda frame:abs(timestamp(frame)-ns))
        delta = abs(timestamp(depth)-ns)/1e9
        rgb_info = self.intrinsics['rgb_info']
        depth_info = self.intrinsics['depth_info']
        if ((rgb_info.width,rgb_info.height) != (data['image_width'],data['image_height'])
                or (depth_info.width,depth_info.height) != (depth.width,depth.height)
                or rgb_info.header.frame_id != data['source_frame_id']
                or depth_info.header.frame_id != depth.header.frame_id):
            raise ValueError('彩色识别框、深度图和相机内参尺寸或坐标不匹配')
        if self.accept_depth is not None:
            if not self.depth_only or delta > .08:
                raise ValueError('目标范围复核需要同步的彩色图和深度图')
            camera=self.tf.lookup_transform('base_link',rgb_info.header.frame_id,rclpy.time.Time()).transform
            raster=depth_m(depth)
            matching=[]
            rejected=[]
            for candidate in candidates:
                try:
                    if self.placed_bottle and len(candidates)==1:
                        try:
                            point,count=upper_label_point(candidate['bbox'],rgb_info,depth_info,raster)
                        except ValueError:
                            point,count=bottle_point(candidate['bbox'],rgb_info,depth_info,raster,
                                                     label_band=self.label_band)
                    else:
                        point,count=bottle_point(candidate['bbox'],rgb_info,depth_info,raster,
                                                 label_band=self.label_band)
                except ValueError as problem:
                    if not self.placed_bottle or len(candidates)!=1:
                        rejected.append(str(problem))
                        continue
                    try:
                        point,count=paired_label_point(candidate['bbox'],rgb_info,depth_info,raster)
                    except ValueError as alternate:
                        rejected.append(str(problem)+'，'+str(alternate))
                        continue
                x,y,z=map(float,to_base(camera,point))
                if .19 < x < 3.5 and abs(y) < 1.5 and -.15 < z < .8 and self.accept_depth(x,y,z):
                    matching.append(dict(x=x,y=y,z=z,stamp_ns=ns,bbox=candidate['bbox'],
                                         valid_points=count,pair_ms=round(1000*delta,1),method='aligned_depth'))
            if not matching:
                if len(rejected)==len(candidates):
                    raise ValueError('、'.join(dict.fromkeys(rejected)))
                raise ValueError('瓶身深度点在抓取范围外，请检查瓶身遮挡与位置')
            if len(matching)>1:
                raise ValueError('抓取范围内出现多个有效瓶身，不能确定目标')
            self.result.append(matching[0])
            return
        candidate = candidates[0]
        try:
            if self.require_floor_lidar:
                raise ValueError('底盘接近使用与雷达一致的地面目标')
            if delta > .08:
                raise ValueError(f'彩色识别框与最近深度帧相差 {1000*delta:.0f} 毫秒')
            point, count = bottle_point(candidate['bbox'], rgb_info, depth_info, depth_m(depth))
            camera = self.tf.lookup_transform('base_link', rgb_info.header.frame_id, rclpy.time.Time())
            x, y, z = map(float, to_base(camera.transform, point))
            method = 'aligned_depth'
        except ValueError as error:
            if self.depth_only or not self.scans:
                raise error
            scan = min(self.scans, key=lambda msg:abs(timestamp(msg)-ns))
            if abs(timestamp(scan)-ns) > 230_000_000:
                raise error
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
            if not np.any(visible):
                raise ValueError('瓶身深度不稳定，瓶底附近也没有雷达回波') from error
            projection = cv2.projectPoints(optical[visible], np.zeros(3), np.zeros(3),
                                           np.array(rgb_info.k).reshape(3,3),
                                           np.array(rgb_info.d))[0][:,0,:]
            x0, y0, x1, y1 = candidate['bbox']
            u, v = projection.T
            matches = ground[near][visible][(x0-4 <= u)&(u <= x1+4)&(y0+3 <= v)&(v <= y1-3)]
            if len(matches) < 3 or np.ptp(matches[:,0]) > .065 or np.ptp(matches[:,1]) > .08:
                raise ValueError(f'识别框 {candidate["bbox"]} 与雷达没有稳定的同一目标，匹配 {len(matches)} 点') from error
            floor[:2] = np.median(matches,axis=0)[:2]
            floor_to_base = self.tf.lookup_transform('base_link', 'base_footprint',
                                                     rclpy.time.Time()).transform
            x, y, z = map(float, to_base(floor_to_base, floor))
            count, method = len(matches), 'floor_lidar'
        if not (.19 < x < 3.5 and abs(y) < 1.5 and -.15 < z < .8):
            raise ValueError('估计位置不在车前可用范围')
        self.result.append(dict(x=x,y=y,z=z,stamp_ns=ns,bbox=candidate['bbox'],
                                valid_points=count,pair_ms=round(1000*delta,1),method=method))

    def detection(self, message):
        try:
            payload = json.loads(message.data)
            if payload.get('status') == 'ok':
                stamp=payload['source_stamp']
                ns=stamp['sec']*1_000_000_000+stamp['nanosec']
                age=(self.node.get_clock().now().nanoseconds-ns)/1e9
                if -.2<age<.95 and (not self.atlas_frames or ns>self.atlas_frames[-1]):
                    self.atlas_frames.append(ns)
                self.estimate(payload)
                self.problem = ''
            else:
                self.problem = 'Atlas 识别服务未就绪'
        except (AttributeError, KeyError, TypeError, ValueError, cv2.error, tf2_ros.TransformException) as exc:
            self.problem = str(exc)

    def confirmed(self, since=0, *, require_depth=False, tolerance=.06):
        now = self.node.get_clock().now().nanoseconds
        cutoff = max(since, now-2_300_000_000)
        if not self.result or now-self.result[-1]['stamp_ns'] > 850_000_000:
            return None
        method = self.result[-1]['method']
        if require_depth and method != 'aligned_depth':
            return None
        data = [row for row in self.result if row['stamp_ns'] > cutoff and row['method']==method][-3:]
        if len(data) != 3:
            return None
        centre = {key:statistics.median(row[key] for row in data) for key in 'xyz'}
        spread = max(math.dist([row[k] for k in 'xyz'], list(centre.values())) for row in data)
        if spread > tolerance:
            return None
        return {**data[-1], **centre, 'frames':3, 'spread_mm':round(1000*spread,1),
                'frame':'base_link', 'units':'m',
                'point_type':'bottle_surface' if method=='aligned_depth' else 'ground_lidar_reference'}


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
        print('【待处理】缺少三帧一致的定位。'+observer.problem, flush=True)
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
