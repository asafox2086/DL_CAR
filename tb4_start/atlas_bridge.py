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
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs):
        return None


def annotated_image(image, detections):
    """Draw results on the exact frame sent to Atlas."""
    height, width = image.shape[:2]
    output = image.copy()
    for detection in detections:
        if not isinstance(detection, dict):
            continue
        box = detection.get('bbox')
        confidence = detection.get('confidence')
        label = detection.get('label')
        if (not isinstance(box, list) or len(box) != 4 or
                not all(isinstance(v, (int, float)) and math.isfinite(v) for v in box) or
                not isinstance(confidence, (int, float)) or not math.isfinite(confidence) or
                not isinstance(label, str)):
            continue
        x1, y1, x2, y2 = (int(round(v)) for v in box)
        x1, x2 = max(0, min(width-1, x1)), max(0, min(width-1, x2))
        y1, y2 = max(0, min(height-1, y1)), max(0, min(height-1, y2))
        if x2 <= x1 or y2 <= y1:
            continue
        color = (45, 210, 255) if label.lower() == 'bottle' else (80, 225, 120)
        cv2.rectangle(output, (x1, y1), (x2, y2), color, 2)
        caption = f'{label[:28]} {confidence:.0%}'
        text_size, baseline = cv2.getTextSize(caption, cv2.FONT_HERSHEY_SIMPLEX, .45, 1)
        tw, th = text_size
        top = max(0, y1-th-baseline-6)
        right = min(width-1, x1+tw+6)
        cv2.rectangle(output, (x1, top), (right, min(height-1, top+th+baseline+6)), color, -1)
        cv2.putText(output, caption, (x1+3, min(height-3, top+th+3)),
                    cv2.FONT_HERSHEY_SIMPLEX, .45, (18, 24, 24), 1, cv2.LINE_AA)
    if width > 640:
        output = cv2.resize(output, (640, max(1, 640*height//width)), interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode('.jpg', output, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise RuntimeError('检测框图像编码失败')
    return encoded.tobytes()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('atlas_ip',type=ipaddress.IPv4Address)
    parser.add_argument('--max-hz',type=float,default=4.0)
    args=parser.parse_args()
    ip=args.atlas_ip
    if str(ip) != '127.0.0.1' and not any(ip in ipaddress.IPv4Network(net) for net in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')):
        parser.error('请提供已确认的局域网 Atlas IPv4 地址')
    if not math.isfinite(args.max_hz) or not 0.5 <= args.max_hz <= 8:
        parser.error('--max-hz 必须在 0.5 到 8 之间')
    url=f'http://{ip}:8765/detect'
    token_file=Path.home()/'.config/tb4-atlas'/f'{ip}.token'
    headers={'Content-Type':'image/jpeg'}
    if token_file.is_file():
        headers['Authorization']='Bearer '+token_file.read_text().strip()
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    cv2.setNumThreads(1)
    node=rclpy.create_node('tb4_atlas_vision')
    pub=node.create_publisher(String,'/atlas/yolo/detections',10)
    annotated_pub=node.create_publisher(CompressedImage,'/atlas/yolo/annotated',qos_profile_sensor_data)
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
                ok,encoded=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,82])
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
                frame_age=1000*(node.get_clock().now().nanoseconds/1e9-stamp.sec-stamp.nanosec/1e9)
                if not -400 < frame_age < 2000:raise RuntimeError('Atlas 返回时源图像已过期')
                payload={'status':'ok','detections':detections[:90],
                    'source_stamp':{'sec':stamp.sec,'nanosec':stamp.nanosec},'source_frame_id':frame.header.frame_id,
                    'image_width':frame.width,'image_height':frame.height,
                    'round_trip_ms':round(1000*(received-sent),1),'frame_age_ms':round(frame_age,1)}
                latency=reply.get('latency_ms')
                if isinstance(latency,(float,int)) and math.isfinite(latency) and latency >= 0:
                    payload['latency_ms']=latency
                if isinstance(reply.get('backend'),str):
                    payload['backend']=reply['backend'][:40]
                if isinstance(reply.get('model'),str):
                    payload['model']=reply['model'][:60]
                jpeg = annotated_image(img, payload['detections'])
                publish(payload)
                if not stop.is_set():
                    annotated = CompressedImage()
                    annotated.header = frame.header
                    annotated.format = 'jpeg'
                    annotated.data = jpeg
                    annotated_pub.publish(annotated)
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
