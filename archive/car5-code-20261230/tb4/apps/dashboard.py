#!/usr/bin/env python3
"""Local, read-only view of live ROS data and the latest actual map."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import math
import os
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from irobot_create_msgs.msg import DockStatus
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import BatteryState, CompressedImage, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from tb4.paths import ROOT, RESOURCES
MAX_AGE = {'battery':15,'dock':5,'camera':3,'scan':2,'odom':2,'map':12,'atlas':4}
ASSETS = {'/':('dashboard.html','text/html; charset=utf-8'),'/dashboard.js':('dashboard.js','text/javascript; charset=utf-8'),
          '/dashboard.css':('dashboard.css','text/css; charset=utf-8')}


class Data:
    def __init__(self):
        self.node=rclpy.create_node('tb4_dashboard')
        self.guard=threading.Lock()
        self.items={}
        self.map_info={}
        self.camera_rev=0
        self.yolo_camera_rev=0
        self.map_rev=0
        self.transform=Buffer()
        self.tf_listener=TransformListener(self.transform,self.node)
        self.latest_map=None
        self.last_scan=self.last_frame=0.
        self.node.create_timer(.5,self.pose)
        map_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions=[
            (BatteryState,'/battery_state',self.battery),(DockStatus,'/dock_status',self.dock),
            (Image,'/oakd/rgb/preview/image_raw',self.camera),
            (Image,'/oakd/rgb/image_raw',self.camera),(Image,'/color/preview/image',self.camera),
            (LaserScan,'/scan',self.scan),(Odometry,'/odom',self.odom),
            (String,'/atlas/yolo/detections',self.atlas),
            (CompressedImage,'/atlas/yolo/annotated',self.yolo_camera)
        ]
        for kind,topic,callback in subscriptions:
            self.node.create_subscription(kind,topic,callback,qos_profile_sensor_data)
        self.node.create_subscription(OccupancyGrid,'/map',self.map_receive,map_qos)

    def put(self,name,val):
        with self.guard:
            self.items[name]=(time.monotonic(),val)

    def battery(self,m):
        percent=round(m.percentage*100,1) if 0<=m.percentage<=1 else None
        state={1:'充电',2:'放电',3:'未充电',4:'满电'}.get(m.power_supply_status,'未知')
        self.put('battery',{'percent':percent,'voltage':round(m.voltage,2) if math.isfinite(m.voltage) else None,'charge':state})

    def dock(self,m):self.put('dock',{'docked':bool(m.is_docked)})

    def odom(self,m):
        v,w=m.twist.twist.linear.x,m.twist.twist.angular.z
        if math.isfinite(v) and math.isfinite(w):
            self.put('odom',{'linear':round(v,3),'angular':round(w,3)})

    def scan(self,m):
        now=time.monotonic()
        if now-self.last_scan<.2:return
        self.last_scan=now
        pts=[]
        nearest=float('inf')
        try:
            t=self.transform.lookup_transform('base_link',m.header.frame_id,rclpy.time.Time()).transform
            q=t.rotation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            offset=(t.translation.x,t.translation.y)
            frame='base_link'
        except Exception:
            yaw=0.;offset=(0.,0.);frame=m.header.frame_id
        for i,r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min<=r<=m.range_max:
                angle=m.angle_min+i*m.angle_increment+yaw
                x=r*math.cos(angle)+offset[0]
                y=r*math.sin(angle)+offset[1]
                nearest=min(nearest,math.hypot(x,y))
                if len(pts)<1500:pts.append([round(x,3),round(y,3)])
        self.put('scan',{'points':pts,'frame':frame,'nearest':round(nearest,2) if pts else None})

    def camera(self,m):
        now=time.monotonic()
        if now-self.last_frame<.2:return
        channels={'rgb8':3,'bgr8':3,'mono8':1,'8UC1':1}.get(m.encoding)
        if not channels or m.width<1 or m.height<1 or m.step<m.width*channels:return
        try:
            image=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*channels]
            if channels==3:
                image=image.reshape(m.height,m.width,3)
                if m.encoding=='rgb8':image=cv2.cvtColor(image,cv2.COLOR_RGB2BGR)
            if m.width>640:image=cv2.resize(image,(640,max(1,640*m.height//m.width)),interpolation=cv2.INTER_AREA)
            ok,out=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,80])
        except (cv2.error,ValueError):return
        if ok:
            with self.guard:
                self.camera_rev+=1
                self.items['camera']=(now,(self.camera_rev,out.tobytes()))
            self.last_frame=now

    def yolo_camera(self,m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
        age=self.node.get_clock().now().nanoseconds/1e9-stamp
        if not -.4<age<3 or not 0<len(m.data)<=512000:
            return
        jpeg=bytes(m.data)
        if not jpeg.startswith(b'\xff\xd8'):
            return
        with self.guard:
            self.yolo_camera_rev+=1
            self.items['yolo_camera']=(time.monotonic(),(self.yolo_camera_rev,jpeg))

    def map_receive(self,m):
        if not 0<m.info.width*m.info.height<=9_000_000:return
        try:
            cells=np.asarray(m.data,np.int8).reshape(m.info.height,m.info.width)
            output=np.full(cells.shape,112,np.uint8)
            mask=cells>=0
            output[mask]=245-2*cells[mask].astype(np.int16)
            ok,raw=cv2.imencode('.png',np.flipud(output))
        except (cv2.error,ValueError):return
        if ok:
            p=m.info.origin.position;q=m.info.origin.orientation
            meta={'width':m.info.width,'height':m.info.height,'scale':m.info.resolution,
                  'x':p.x,'y':p.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
            with self.guard:
                self.map_rev+=1
                self.items['map']=(time.monotonic(),(self.map_rev,raw.tobytes(),meta))
            self.latest_map=m.header.frame_id

    def pose(self):
        if not self.latest_map:return
        try:
            t=self.transform.lookup_transform(self.latest_map,'base_link',rclpy.time.Time())
            stamp=t.header.stamp.sec+t.header.stamp.nanosec/1e9
            now=self.node.get_clock().now().nanoseconds/1e9
            if not -.3<now-stamp<2:return
            p=t.transform.translation;q=t.transform.rotation
            self.put('pose',{'x':p.x,'y':p.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))})
        except Exception:pass

    def atlas(self,m):
        try:
            if len(m.data)>30000:return
            obj=json.loads(m.data)
            if not isinstance(obj,dict):return
            detections=obj.get('detections')
            valid=obj.get('status')=='ok' and isinstance(detections,list)
            latency=obj.get('latency_ms')
            self.put('atlas',{
                'status':obj.get('status'),
                'count':len(detections) if valid else None,
                'bottles':sum(isinstance(d,dict) and d.get('label')=='bottle' for d in detections) if valid else None,
                'model':obj.get('model') if isinstance(obj.get('model'),str) else None,
                'latency_ms':round(latency,1) if isinstance(latency,(int,float)) and math.isfinite(latency) else None,
                'source':'/atlas/yolo/detections'})
        except (TypeError,ValueError):pass

    def get(self,key,max_age=None):
        with self.guard:
            t,value=self.items.get(key,(0,None))
        return value if max_age is None or time.monotonic()-t<max_age else None

    def state(self):
        data={k:self.get(k,v) for k,v in MAX_AGE.items() if k not in ('camera','map')}
        cam=self.get('camera',3); grid=self.get('map'); annotated=self.get('yolo_camera',3)
        data['camera']=None if cam is None else cam[0]
        data['yolo_camera']=None if annotated is None else annotated[0]
        data['map']=None if grid is None else {'revision':grid[0],'meta':grid[2],'fresh':self.get('map',12) is not None}
        data['pose']=self.get('pose',2)
        if data['map'] is None:
            try:
                stamp=(ROOT/'maps/latest_saved.txt').read_text().strip()
                if len(stamp)==15 and stamp[8]=='_' and (stamp[:8]+stamp[9:]).isdigit() and (ROOT/'maps'/stamp/'map.pgm').is_file():
                    data['saved_map']=stamp
            except OSError:pass
        return data


class Server(ThreadingHTTPServer):
    def verify_request(self, request, client):
        return client[0] in self.peers


class Handler(BaseHTTPRequestHandler):
    def send(self,code,kind,body):
        self.send_response(code)
        self.send_header('Content-Type',kind)
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"default-src 'self'; frame-ancestors 'none'")
        self.send_header('Content-Length',str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path=self.path.split('?',1)[0]
        data=self.server.data
        if path in ASSETS:
            filename,kind=ASSETS[path]
            return self.send(200,kind,(RESOURCES/filename).read_bytes())
        if path=='/api/status':
            return self.send(200,'application/json',json.dumps(data.state(),ensure_ascii=False,allow_nan=False).encode())
        if path=='/api/camera.jpg':
            frame=data.get('camera',3)
            if frame:return self.send(200,'image/jpeg',frame[1])
        if path=='/api/yolo.jpg':
            frame=data.get('yolo_camera',3)
            if frame:return self.send(200,'image/jpeg',frame[1])
        if path=='/api/map.png':
            grid=data.get('map')
            if grid:return self.send(200,'image/png',grid[1])
        if path=='/api/saved.png':
            stamp=data.state().get('saved_map')
            if stamp:
                img=cv2.imread(str(ROOT/'maps'/stamp/'map.pgm'),cv2.IMREAD_GRAYSCALE)
                if img is not None:
                    ok,encoded=cv2.imencode('.png',img)
                    if ok:return self.send(200,'image/png',encoded.tobytes())
        self.send(404,'text/plain; charset=utf-8','暂时没有该数据'.encode())

    def log_message(self,*args):
        return None


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--bind')
    ap.add_argument('--peer',action='append',default=[])
    ap.add_argument('--port',type=int,default=8090)
    a=ap.parse_args()
    ssh=os.environ.get('SSH_CONNECTION','').split()
    bind=str(ipaddress.IPv4Address(a.bind or (ssh[2] if len(ssh)==4 else '127.0.0.1')))
    peers={'127.0.0.1'}|{str(ipaddress.IPv4Address(x)) for x in a.peer}
    if len(ssh)==4:peers.add(str(ipaddress.IPv4Address(ssh[0])))
    if bind=='0.0.0.0':ap.error('请指定本车的具体 IP')
    rclpy.init()
    cv2.setNumThreads(1)
    data=Data()
    try:
        with Server((bind,a.port),Handler) as server:
            server.data=data
            server.peers=peers
            t=threading.Thread(target=rclpy.spin,args=(data.node,),daemon=True)
            t.start()
            print(f'【网页就绪】http://{bind}:{a.port}/  允许：{", ".join(sorted(peers))}',flush=True)
            print('保持本窗口打开。Ctrl+C 停止网页；网页不接收移动命令。',flush=True)
            def stop(_signum,_frame):
                raise KeyboardInterrupt
            signal.signal(signal.SIGINT,stop)
            signal.signal(signal.SIGTERM,stop)
            try:server.serve_forever()
            except KeyboardInterrupt:pass
            finally:rclpy.try_shutdown();t.join(timeout=2)
    finally:
        data.node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':main()


