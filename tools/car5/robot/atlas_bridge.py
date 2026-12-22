#!/usr/bin/env python3
"""Use the existing on-LAN Atlas /detect service. Vision only."""
import argparse
import ipaddress
import json
import math
from pathlib import Path
import signal
import threading
import time
import urllib.request

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import String


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs):
        return None


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('atlas_ip',type=ipaddress.IPv4Address)
    parser.add_argument('--max-hz',type=float,default=4.0)
    parser.add_argument('--near-view', action='store_true', help='Use lower central crop for stationary near-field inspection')
    args=parser.parse_args()
    ip=args.atlas_ip
    # 127.0.0.1 is the robot-side listener of a classroom SSH tunnel.
    if not any(ip in ipaddress.IPv4Network(net) for net in ('127.0.0.1/32','10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')):
        parser.error('请提供已确认的局域网 Atlas IPv4 地址')
    if not math.isfinite(args.max_hz) or not 0.5 <= args.max_hz <= 8:
        parser.error('--max-hz 必须在 0.5 到 8 之间')
    url=f'http://{ip}:8765/detect'
    token_dir='tb4-atlas-g03-23009403' if str(ip)=='127.0.0.1' else 'tb4-atlas'
    token_file=Path.home()/'.config'/token_dir/f'{ip}.token'
    headers={'Content-Type':'image/jpeg'}
    if token_file.is_file():
        headers['Authorization']='Bearer '+token_file.read_text().strip()
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    cv2.setNumThreads(1)
    node=rclpy.create_node('tb4_atlas_vision')
    pub=node.create_publisher(String,'/atlas/yolo/detections',10)
    guard=threading.Lock()
    stop=threading.Event()
    for signum in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(signum,lambda *_: stop.set())
    latest=[None]
    errors=0
    last_result=0.

    def camera(msg):
        if msg.encoding not in ('rgb8','bgr8') or not 0<msg.height*msg.width<=2_000_000:return
        sec=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if not -.4<node.get_clock().now().nanoseconds/1e9-sec<2:return
        with guard:latest[0]=msg

    node.create_subscription(Image,'/oakd/rgb/preview/image_raw',camera,qos_profile_sensor_data)

    def publish(data):
        if stop.is_set():return
        msg=String()
        msg.data=json.dumps(data,ensure_ascii=False,allow_nan=False)
        pub.publish(msg)

    def work():
        nonlocal errors,last_result
        seen=None
        next_request=0.
        while not stop.wait(max(.025,next_request-time.monotonic())):
            with guard:frame=latest[0]
            if frame is None:continue
            stamp=frame.header.stamp
            key=(frame.header.frame_id,stamp.sec,stamp.nanosec)
            if key==seen:continue
            seen=key
            if not -.4<node.get_clock().now().nanoseconds/1e9-stamp.sec-stamp.nanosec/1e9<2:continue
            try:
                arr=np.frombuffer(frame.data,np.uint8).reshape(frame.height,frame.step)[:,:frame.width*3]
                img=arr.reshape(frame.height,frame.width,3)
                if frame.encoding=='rgb8':img=cv2.cvtColor(img,cv2.COLOR_RGB2BGR)
                if args.near_view:
                    side = min(frame.width*3//5, frame.height)
                    left = (frame.width-side)//2
                    top = frame.height-side
                    img = img[top:,left:left+side]
                ok,encoded=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,92 if args.near_view else 82])
                if not ok:raise RuntimeError('JPEG 编码失败')
                request=urllib.request.Request(url,encoded.tobytes(),headers,method='POST')
                sent=time.monotonic()
                with opener.open(request,timeout=2.5) as response:
                    raw=response.read(150001)
                received=time.monotonic()
                next_request=sent+1/args.max_hz
                if len(raw)>150000:raise RuntimeError('Atlas 响应过长')
                reply=json.loads(raw)
                detections=reply.get('detections') if isinstance(reply,dict) else None
                if not isinstance(detections,list):raise RuntimeError('Atlas 缺少 detections 列表')
                if args.near_view:
                    for item in detections:
                        x0,y0,x1,y1 = item['bbox']
                        if not (0 <= x0 < x1 <= side and 0 <= y0 < y1 <= side):
                            raise ValueError('识别框超出近距画面')
                        item['bbox'] = [x0+left,y0+top,x1+left,y1+top]
                frame_age=1000*(node.get_clock().now().nanoseconds/1e9-stamp.sec-stamp.nanosec/1e9)
                if not -400 < frame_age < 2000:raise RuntimeError('Atlas 返回时源图像已过期')
                payload={'status':'ok','detections':detections[:90],
                    'source_stamp':{'sec':stamp.sec,'nanosec':stamp.nanosec},'source_frame_id':frame.header.frame_id,
                    'image_width':frame.width,'image_height':frame.height,
                    'round_trip_ms':round(1000*(received-sent),1),'frame_age_ms':round(frame_age,1)}
                latency=reply.get('latency_ms')
                if args.near_view:
                    payload['source_roi_xywh'] = [left,top,side,side]
                if isinstance(latency,(float,int)) and math.isfinite(latency) and latency >= 0:
                    payload['latency_ms']=latency
                if isinstance(reply.get('backend'),str):
                    payload['backend']=reply['backend'][:40]
                if isinstance(reply.get('model'),str):
                    payload['model']=reply['model'][:60]
                publish(payload)
                if time.monotonic()-last_result>=2:
                    print(f"【识别】{len(detections)} 个目标，HTTP 往返 {payload['round_trip_ms']} 毫秒，图像龄 {payload['frame_age_ms']} 毫秒",flush=True)
                    last_result=time.monotonic()
                errors=0
            except (OSError,ValueError,RuntimeError,cv2.error) as e:
                errors+=1
                next_request=time.monotonic()+min(4.,.5*errors)
                if errors==1 or errors%5==0:print('【待处理】Atlas 请求失败：'+str(e),flush=True)
                publish({'status':'atlas_offline','detections':[]})
    worker=threading.Thread(target=work,daemon=True)
    worker.start()
    try:
        print(f'【识别启动】等待本车新相机帧，将其发送给已指定的 Atlas：{url}',flush=True)
        while not stop.is_set():
            rclpy.spin_once(node,timeout_sec=.15)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        stop.set()
        worker.join(timeout=3.1)
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':main()
