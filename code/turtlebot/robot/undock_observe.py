"""One-shot, read-only dock transition check. No arm bus and no motion publisher."""
from datetime import datetime,timezone
import json
import math
import os
from pathlib import Path
import time

ROOT=Path(__file__).resolve().parent


class Gate:
    def __init__(self):
        self.docks=[]
        self.undocked_at=None

    def update(self,now,docked):
        if docked or (self.docks and now-self.docks[-1]>3.0):
            self.docks=[]
            self.undocked_at=None
        if not docked:
            self.docks=(self.docks+[now])[-2:]
            if len(self.docks)==2 and self.undocked_at is None:
                self.undocked_at=now

    def ready(self,now):
        return self.undocked_at is not None and now-self.docks[-1]<3.0


def main():
    from arm_control import identity
    import rclpy
    from irobot_create_msgs.msg import DockStatus,HazardDetectionVector
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState,LaserScan
    from rclpy.qos import qos_profile_sensor_data as qos
    from rgbd_check import TOPICS,closest_pair,timestamp,depth_m
    from collections import deque
    import numpy as np
    if identity()!='02:00:00:00:00:03':
        raise RuntimeError('unexpected vehicle')
    out=ROOT/'reports'
    out.mkdir(exist_ok=True)
    job=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    info=out/('undock_'+job+'.json')
    gate=Gate()
    latest={}
    values={}
    frames={'rgb':deque(maxlen=4),'depth':deque(maxlen=4)}
    start=time.monotonic()
    def event(name,value):
        latest[name]=time.monotonic()
        values[name]=value
    def write(state):
        row=dict(job=job,pid=os.getpid(),utc=datetime.now(timezone.utc).isoformat(),
                 state=state,values=values,age_s={k:round(time.monotonic()-t,3) for k,t in latest.items()})
        tmp=info.with_suffix('.pending')
        tmp.write_text(json.dumps(row,allow_nan=False)+'\n')
        tmp.replace(info)
        print(info.name,state,flush=True)
    def dock(m):
        gate.update(time.monotonic(),bool(m.is_docked))
        event('dock',bool(m.is_docked))
    def fresh(name,age):
        return name in latest and time.monotonic()-latest[name]<age
    def odom(m):
        if -.3<(n.get_clock().now().nanoseconds-timestamp(m))*1e-9<.65:
            t=m.twist.twist
            event('still',max(abs(t.linear.x),abs(t.angular.z))<=.008)
    def laser(m):
        event('lidar_points',sum(math.isfinite(x) and m.range_min<=x<=m.range_max for x in m.ranges))
    def battery(m):
        if 0<=m.percentage<=1:event('battery_pct',round(100*m.percentage,1))
    rclpy.init()
    n=rclpy.create_node('group3_undock_observe')
    n.create_subscription(DockStatus,'/dock_status',dock,qos)
    n.create_subscription(BatteryState,'/battery_state',battery,qos)
    n.create_subscription(HazardDetectionVector,'/hazard_detection',lambda m:event('hazards',len(m.detections)),qos)
    n.create_subscription(Odometry,'/odom',odom,qos)
    n.create_subscription(LaserScan,'/scan',laser,qos)
    active=False
    last_write=-1e9
    first=None
    try:
        while rclpy.ok() and time.monotonic()-start<7200:
            rclpy.spin_once(n,timeout_sec=.25)
            now=time.monotonic()
            if not active:
                if now-last_write>60 and fresh('dock',3.) and fresh('battery_pct',12.):
                    write('waiting_docked' if values['dock'] else 'checking_transition')
                    last_write=now
                if now-latest.get('dock',start)>35:
                    write('dock_telemetry_lost')
                    return
                if not gate.ready(now):continue
                active=True
                first=now
                write('undocked_checking')
                for key in frames:
                    n.create_subscription(*TOPICS[key],frames[key].append,qos)
            if values.get('dock'):
                write('redocked')
                return
            pair=closest_pair(frames,n.get_clock().now().nanoseconds)
            if pair is not None and timestamp(pair[2])!=values.get('rgbd',{}).get('stamp'):
                _,_,rgb,depth=pair
                gap=abs(timestamp(rgb)-timestamp(depth))/1e6
                z=depth_m(depth)
                valid=int(np.count_nonzero(np.isfinite(z)&(z>0)))
                if gap<=60 and valid>0:
                    event('rgbd',dict(gap_ms=round(gap,3),valid_depth=valid,stamp=timestamp(rgb)))
            if (gate.ready(now) and fresh('still',.6) and values['still'] and
                fresh('hazards',1.2) and values['hazards']==0 and fresh('lidar_points',.8)
                and values['lidar_points']>0 and fresh('rgbd',1.0)):
                write('sensor_check_passed')
                return
            if now-first>55:
                write('check_current_telemetry')
                return
        write('wait_expired')
    except Exception as e:
        values['issue']=str(e)
        write('observer_error')
        raise
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    import fcntl
    with (ROOT/'undock_observe.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        main()
