#!/usr/bin/env python3
"""Read-only acceptance of the already deployed Atlas ROS bridge."""
import json
import statistics
import time
import rclpy
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
n=rclpy.create_node('newcomer_atlas_check')
frames=[]
def sample(msg):
    try:
        d=json.loads(msg.data)
        if not isinstance(d,dict) or d.get('status')!='ok' or not isinstance(d.get('detections'),list):
            return
        stamp=d.get('source_stamp')
        if not isinstance(stamp,dict):return
        ns=stamp['sec']*1_000_000_000+stamp['nanosec']
        age=(n.get_clock().now().nanoseconds-ns)/1e9
        if -.4<age<2 and (not frames or stamp!=frames[-1].get('source_stamp')):frames.append(d)
    except (KeyError,TypeError,ValueError):pass
n.create_subscription(String,'/atlas/yolo/detections',sample,qos_profile_sensor_data)
try:
    print('【检测】订阅 /atlas/yolo/detections。请先启动已部署的 Atlas 推理和 ROS 桥。',flush=True)
    deadline=time.monotonic()+12
    while time.monotonic()<deadline and len(frames)<10:
        rclpy.spin_once(n,timeout_sec=.15)
    if len(frames)<2:
        print('【待处理】未收到两条有效识别消息，请查 Atlas 地址、推理服务和 ROS 桥。',flush=True)
        raise SystemExit(2)
    last=frames[-1]
    print(f"【通过】收到 {len(frames)} 帧识别，最近一帧检测数量：{len(last['detections'])}",flush=True)
    summary={'backend':last.get('backend'),'model':last.get('model'),
             'bottles':[v for v in last['detections'] if isinstance(v,dict) and v.get('label')=='bottle']}
    for key in ('latency_ms','round_trip_ms','frame_age_ms'):
        samples=[f[key] for f in frames if isinstance(f.get(key),(int,float))]
        if samples:summary[key+'_median']=round(statistics.median(samples),1)
    print(json.dumps(summary,ensure_ascii=False),flush=True)
finally:
    n.destroy_node()
    rclpy.shutdown()

