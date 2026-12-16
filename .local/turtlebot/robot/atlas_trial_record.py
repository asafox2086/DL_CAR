"""Read-only ROS recorder. One take per BottleGuide, also works for the stock launcher."""
from collections import deque
import csv, datetime, fcntl, json, os, shutil, sys, time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from rgbd_check import image_data, timestamp

ROOT = Path(__file__).resolve().parent
TZ = datetime.timezone(datetime.timedelta(hours=8))


def guide():
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            if proc.stat().st_uid != os.getuid() or proc.joinpath('comm').read_bytes().strip()!=b'python3':
                continue
            args=proc.joinpath('cmdline').read_bytes().split(b'\0')
            if b'--guide' in args and any(a.split(b'/')[-1]==b'bottle_pick.py' for a in args):
                if (proc/'cwd').resolve()==ROOT:
                    return proc.name
        except (OSError,RuntimeError):
            continue


class Take:
    def __init__(self, name):
        stamp=datetime.datetime.now(TZ).strftime('%Y%m%d_%H%M%S_%f')
        self.folder=ROOT/'reports'/'atlas_trials'/(stamp+'_'+name)
        (self.folder/'rgb').mkdir(parents=True,exist_ok=False)
        self.log=(self.folder/'detections.jsonl').open('w',encoding='utf8',buffering=1)
        self.f=(self.folder/'frames.csv').open('w',encoding='utf-8-sig',newline='',buffering=1)
        self.table=csv.writer(self.f)
        self.table.writerow(['seq','source_ns','time_utc8','image','status','detections','bottles',
                             'max_bottle_confidence','inference_ms','round_trip_ms','frame_age_ms','model','backend'])
        self.count=self.matched=self.hit=self.offline=0
        print('START',self.folder.name,flush=True)

    def append(self, payload, ring):
        self.count+=1
        rec={'seq':self.count,'received_ns':time.time_ns(),'atlas':payload}
        ts=payload.get('source_stamp')
        ns=ts['sec']*10**9+ts['nanosec'] if ts else None
        name=''
        if ns is not None:
            msg=next((m for m in reversed(ring) if timestamp(m)==ns and
                      m.header.frame_id==payload['source_frame_id'] and
                      (m.width,m.height)==(payload['image_width'],payload['image_height'])),None)
            if msg is not None and msg.encoding in ('rgb8','bgr8'):
                img=image_data(msg,np.uint8,3)
                if msg.encoding=='rgb8':img=cv2.cvtColor(img,cv2.COLOR_RGB2BGR)
                name=f'rgb/{self.count:06}.jpg'
                if not cv2.imwrite(str(self.folder/name),img,[cv2.IMWRITE_JPEG_QUALITY,94]):
                    raise IOError('JPEG write failed')
                self.matched+=1
        ds=payload.get('detections',[])
        bottles=[d['confidence'] for d in ds if d.get('label')=='bottle']
        self.hit+=int(bool(bottles))
        self.offline+=int(payload.get('status')!='ok')
        rec.update(source_ns=ns,image=name)
        self.log.write(json.dumps(rec,ensure_ascii=False,allow_nan=False)+'\n')
        when=datetime.datetime.fromtimestamp(ns/1e9,TZ).isoformat(timespec='milliseconds') if ns else ''
        self.table.writerow([self.count,ns,when,name,payload.get('status'),len(ds),len(bottles),
                             max(bottles,default=''),*[payload.get(k,'') for k in
                             ('latency_ms','round_trip_ms','frame_age_ms','model','backend')]])
        if self.count%40==0:
            self.f.flush();self.log.flush()
            if shutil.disk_usage(self.folder).free < 1024**3:raise IOError('low disk')

    def finish(self):
        self.log.close();self.f.close()
        summary=dict(events=self.count,matched=self.matched,bottle_frames=self.hit,offline=self.offline)
        (self.folder/'complete.json').write_text(json.dumps(summary),encoding='utf8')
        print('END',self.folder.name,summary,flush=True)


def main():
    if Path('/sys/class/net/wlan0/address').read_text().strip()!='e4:5f:01:cf:19:d6':
        raise RuntimeError('wrong robot')
    os.umask(0o077)
    probe=sys.argv[1:]==['--sample']
    lock=(ROOT/('atlas_sample.lock' if probe else 'atlas_record.lock')).open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    node=rclpy.create_node('g03_atlas_sample' if probe else 'g03_atlas_recorder')
    ring=deque(maxlen=48)
    active=None
    current=None
    until=time.monotonic()+9 if probe else float('inf')
    next_check=0
    def result(msg):
        if active:
            try: active.append(json.loads(msg.data),ring)
            except (ValueError,KeyError,TypeError,cv2.error) as exc: print('invalid event',exc,flush=True)
    node.create_subscription(Image,'/oakd/rgb/preview/image_raw',ring.append,qos_profile_sensor_data)
    node.create_subscription(String,'/atlas/yolo/detections',result,30)
    print('READY',flush=True)
    try:
        while rclpy.ok() and time.monotonic()<until:
            now=time.monotonic()
            if now>=next_check:
                running='sample' if probe else guide()
                if running and current!=running:
                    if active:active.finish()
                    active=Take(running)
                    current=running
                if running: last=now
                elif active and now-last>2.2:
                    active.finish()
                    current=active=None
                next_check=now+.3
            rclpy.spin_once(node,timeout_sec=.08)
    finally:
        if active: active.finish()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':main()
