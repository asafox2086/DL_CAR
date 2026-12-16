#!/usr/bin/env python3
"""Export a fresh live ROS 2 OccupancyGrid as Nav2-compatible PGM and YAML."""
from datetime import datetime
import math
import os
from pathlib import Path
import tempfile
import time
from zoneinfo import ZoneInfo

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def save(grid):
    info=grid.info
    area=info.width*info.height
    p=info.origin.position
    q=info.origin.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    if not 0<area<=9_000_000 or not 0<info.resolution<=1 or not all(map(math.isfinite,(p.x,p.y,yaw))):
        raise RuntimeError('地图尺寸、分辨率或原点无效')
    cells=np.asarray(grid.data,np.int8).reshape(info.height,info.width)
    image=np.full(cells.shape,205,np.uint8)
    image[(cells>=0)&(cells<=25)]=254
    image[cells>=65]=0
    if not np.any(cells>=0):
        raise RuntimeError('当前地图没有已知格子')
    now=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
    root=Path(__file__).resolve().parent/'maps'
    root.mkdir(exist_ok=True)
    target=root/now
    if target.exists():
        raise RuntimeError('同一秒已保存过地图，请稍后再试')
    yaml=(f'image: map.pgm\nmode: trinary\nresolution: {info.resolution:.9g}\n'
          f'origin: [{p.x:.9g}, {p.y:.9g}, {yaw:.9g}]\nnegate: 0\n'
          'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    with tempfile.TemporaryDirectory(prefix='.save-',dir=root) as workspace:
        folder=Path(workspace)/now
        folder.mkdir()
        (folder/'map.pgm').write_bytes(f'P5\n{info.width} {info.height}\n255\n'.encode()+np.flipud(image).tobytes())
        (folder/'map.yaml').write_text(yaml,encoding='utf-8')
        folder.rename(target)
        pointer=Path(workspace)/'latest_saved.txt'
        pointer.write_text(now+'\n',encoding='ascii')
        os.replace(pointer,root/'latest_saved.txt')
    print(f'【完成】已保存 {info.width}×{info.height} 地图：{target}',flush=True)


def main():
    rclpy.init()
    n=rclpy.create_node('tb4_export_occupancy_grid')
    received=[]
    def callback(m):
        stamp=m.header.stamp.sec + m.header.stamp.nanosec/1e9
        age=n.get_clock().now().nanoseconds/1e9-stamp
        if stamp>0 and -.4<age<10:
            received[:] = [m]
    n.create_subscription(OccupancyGrid,'/map',callback,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
    try:
        print('【保存】等待实时 /map 消息。请保持 SLAM 运行。',flush=True)
        end=time.monotonic()+18
        while not received and time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.2)
        if not received:raise RuntimeError('未收到时间有效的地图，未修改最新版本指针')
        save(received[0])
    except (RuntimeError,OSError,ValueError) as e:
        print(f'【失败】{e}',flush=True)
        raise SystemExit(2)
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':main()
