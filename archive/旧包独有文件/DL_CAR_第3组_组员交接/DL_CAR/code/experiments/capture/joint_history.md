# 单次关节与夹爪测试记录

以下程序绑定采集当时的机械臂姿态、负载、开合参考和现场条件。它们包含上力或运动指令，仅供复核采样、限幅和停止判据。设备标识已替换为示例。实车操作应使用主项目的当前版本及本车标定。

## 12 月 12 日关节初测与复测

```python
import fcntl,time,datetime,json,signal
import arm_control as c
from irobot_create_msgs.msg import DockStatus
from rclpy.qos import qos_profile_sensor_data
def check(ok,why):
 if not ok:raise RuntimeError(why)
mac=c.identity()
dev=c.port()
check(mac=='02:00:00:00:00:03' and 'GROUP003' in dev.name,'identity')
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),mac,dev,flush=True)
c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
s=c.Station()
dock=[]
s.node.create_subscription(DockStatus,'/dock_status',lambda m:dock.append((time.monotonic(),m.is_docked)),qos_profile_sensor_data)
def guard():
 s.verify()
 check(dock and not dock[-1][1] and time.monotonic()-dock[-1][0]<3,'dock')
def stop(*_):raise KeyboardInterrupt
for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):signal.signal(sig,stop)
with (c.ROOT/'keyboard.lock').open('a') as lock:
 fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 end=time.monotonic()+5
 while not dock and time.monotonic()<end:c.rclpy.spin_once(s.node,timeout_sec=.1)
 s.ready()
 a=c.Arm(dev)
 changed=False
 try:
  c.load_config(mac,dev,a)
  check(a.drive_modes[11]==4 and a.operating_modes[11]==3,'mode')
  saved=a.read(11,108,4),a.read(11,112,4)
  lo,hi=a.read(11,52,4)+8,a.read(11,48,4)-8
  d=a.sample()
  pos={i:m['pos'] for i,m in d.items()}
  x=pos[11]
  print('start',json.dumps(d),flush=True)
  check(all(not m['torque'] for m in d.values()),'axis already enabled')
  check(all(abs(pos[i]-v)<=8 for i,v in zip(c.IDS,[3041,2758,1142,3452,4073])),'pose changed')
  check(lo<x-5 and x+22<hi,'range')
  time.sleep(.25)
  guard()
  check(all(abs(m['pos']-pos[i])<=2 and not m['torque'] for i,m in a.sample().items()),'unstable')
  changed=True
  a.write(11,108,4,150)
  a.write(11,112,4,650)
  a.write(11,116,4,x)
  a.write(11,64,1,1)
  def read():
   guard()
   state=a.sample()
   m=state[11]
   check(m['torque']==1 and abs(m['current_ticks'])<90 and x-5<=m['pos']<=x+20,'joint 11')
   check(all(not v['torque'] and abs(v['pos']-pos[i])<=5 for i,v in state.items() if i!=11),'other axes')
   return m
  time.sleep(.15)
  check(abs(read()['pos']-x)<=3,'start deviation')
  for target in (x+15,x):
   guard()
   a.write(11,116,4,target)
   t=time.monotonic()
   hist=[]
   while time.monotonic()-t<1.1:
    m=read()
    hist.append([round(time.monotonic()-t,3),m['pos'],m['current_ticks'],m['voltage']])
    time.sleep(.035)
   print(json.dumps(dict(target=target,actual=m['pos'],samples=hist)),flush=True)
   check(len(hist)>=4 and abs(m['pos']-target)<=4,'tracking')
 finally:
  if changed:
   a.write(11,64,1,0)
   check(a.read(11,64,1)==0,'release')
   a.write(11,108,4,saved[0])
   a.write(11,112,4,saved[1])
  time.sleep(.25)
  final=a.sample()
  print('end',json.dumps(final),flush=True)
  a.port.closePort()
  s.node.destroy_node()
  c.rclpy.try_shutdown()
 check(abs(final[11]['pos']-x)<=4,'final error')
 print('PASS',flush=True)
```

第二次使用上面的脚本，起点对照值改为 [1596,3225,671,3154,4074]。

## 12 月 12 日反向复测

```python
import fcntl,time,datetime,json,signal
import arm_control as c
from irobot_create_msgs.msg import DockStatus
from rclpy.qos import qos_profile_sensor_data
def check(ok,why):
 if not ok:raise RuntimeError(why)
mac=c.identity()
dev=c.port()
check(mac=='02:00:00:00:00:03' and 'GROUP003' in dev.name,'identity')
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),mac,dev,flush=True)
c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
s=c.Station()
dock=[]
s.node.create_subscription(DockStatus,'/dock_status',lambda m:dock.append((time.monotonic(),m.is_docked)),qos_profile_sensor_data)
def guard():
 s.verify()
 check(dock and not dock[-1][1] and time.monotonic()-dock[-1][0]<3,'dock')
def stop(*_):raise KeyboardInterrupt
for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):signal.signal(sig,stop)
with (c.ROOT/'keyboard.lock').open('a') as lock:
 fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 end=time.monotonic()+5
 while not dock and time.monotonic()<end:c.rclpy.spin_once(s.node,timeout_sec=.1)
 s.ready()
 a=c.Arm(dev)
 changed=False
 try:
  c.load_config(mac,dev,a)
  check(a.drive_modes[11]==4 and a.operating_modes[11]==3,'mode')
  saved=a.read(11,108,4),a.read(11,112,4)
  lo,hi=a.read(11,52,4)+8,a.read(11,48,4)-8
  d=a.sample()
  pos={i:m['pos'] for i,m in d.items()}
  x=pos[11]
  print('start',json.dumps(d),flush=True)
  check(all(not m['torque'] for m in d.values()),'axis already enabled')
  check(all(abs(pos[i]-v)<=3 for i,v in zip(c.IDS,[1600,3225,672,3154,4074])),'pose changed')
  check(lo<x-20 and x+5<hi,'range')
  time.sleep(.25)
  guard()
  check(all(abs(m['pos']-pos[i])<=2 and not m['torque'] for i,m in a.sample().items()),'unstable')
  changed=True
  a.write(11,108,4,150)
  a.write(11,112,4,650)
  a.write(11,116,4,x)
  a.write(11,64,1,1)
  def read():
   guard()
   state=a.sample()
   m=state[11]
   check(m['torque']==1 and abs(m['current_ticks'])<90 and x-20<=m['pos']<=x+5,'joint 11')
   check(all(not v['torque'] and abs(v['pos']-pos[i])<=5 for i,v in state.items() if i!=11),'other axes')
   return m
  time.sleep(.15)
  check(abs(read()['pos']-x)<=3,'start deviation')
  for target in (x-15,x):
   before=read()['pos']
   guard()
   a.write(11,116,4,target)
   t=time.monotonic()
   hist=[]
   while time.monotonic()-t<1.6:
    m=read()
    hist.append([round(time.monotonic()-t,3),m['pos'],m['current_ticks'],m['voltage']])
    time.sleep(.035)
   print(json.dumps(dict(target=target,actual=m['pos'],samples=hist)),flush=True)
   progress=(m['pos']-before)*(1 if target>before else -1)
   check(len(hist)>=6 and abs(m['pos']-target)<=12 and progress>=4,'tracking')
 finally:
  if changed:
   a.write(11,64,1,0)
   check(a.read(11,64,1)==0,'release')
   a.write(11,108,4,saved[0])
   a.write(11,112,4,saved[1])
  time.sleep(.25)
  final=a.sample()
  print('end',json.dumps(final),flush=True)
  a.port.closePort()
  s.node.destroy_node()
  c.rclpy.try_shutdown()
 check(abs(final[11]['pos']-x)<=12,'final error')
 print('PASS',flush=True)
```

## 12 月 15 日当前位置保持

```python
from bottle_pick import *
from arm_control import lock_positions
import datetime
def require(ok,why):
    if not ok:raise RuntimeError(why)
def operate(arm,station,bounds):
    reference=[3074,2176,2146,2636,4030]
    def read(enabled,expected,max_difference=4):
        station.verify()
        v=arm.sample(require_torque=enabled)
        check_supply(v)
        for i,ref in zip(IDS,expected):
            m=v[i]
            require(m["torque"]==int(enabled) and bounds[i][0]<=m["pos"]<=bounds[i][1],("state",i,m))
            require(abs(m["pos"]-ref)<=max_difference and abs(m["goal"]-m["pos"])<=12,("drift",i,m))
        return v
    for j in range(8):
        v=read(False,reference)
        time.sleep(.08)
    print("before",json.dumps(v))
    station.verify()
    v=hold(arm)
    for j in range(14):
        v=read(True,reference,8)
        time.sleep(.08)
    require(arm.read(15,102,2)==65,'jaw current')
    print('hold stable')
    print("end",json.dumps(arm.sample()))
mac=identity()
dev=port()
require(mac=='02:00:00:00:00:03' and 'GROUP003' in dev.name, "identity")
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),mac,dev)
rclpy.init()
s=Station()
try:
    s.require_off_dock()
    s.ready()
    with (ROOT/'keyboard.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        arm=Arm(dev)
        try:
            config=load_config(mac,dev,arm)
            bounds={i:(arm.read(i,52,4)+8,arm.read(i,48,4)-8) for i in IDS}
            operate(arm,s,bounds)
        except BaseException:
            if arm.motion_started:lock_positions(arm)
            print("last",json.dumps(arm.sample()))
            raise
        finally:arm.port.closePort()
finally:
    s.node.destroy_node()
    rclpy.try_shutdown()
```

## 12 月 15 日夹爪点动 A

```python
from bottle_pick import *
from arm_control import lock_positions
import datetime
def require(ok,why):
    if not ok:raise RuntimeError(why)
def operate(arm,station,bounds):
    reference=[3075,2178,2144,2633,4031]
    def read(enabled,expected,max_difference=4):
        station.verify()
        v=arm.sample(require_torque=enabled)
        check_supply(v)
        for i,ref in zip(IDS,expected):
            m=v[i]
            require(m["torque"]==int(enabled) and bounds[i][0]<=m["pos"]<=bounds[i][1],("state",i,m))
            require(abs(m["pos"]-ref)<=max_difference and abs(m["goal"]-m["pos"])<=12,("drift",i,m))
        return v
    for j in range(8):
        v=read(True,reference)
        time.sleep(.08)
    print("before",json.dumps(v))
    require(arm.read(15,102,2)==65,'jaw current')
    require(abs(v[15]['current_ticks'])<=5,"initial load")
    initial=v[15]['pos']
    guided_jog(arm,station,bounds,15,-24)
    reference[-1]=initial-24
    for j in range(5):
        v=read(True,reference,8)
        time.sleep(.07)
    print("end",json.dumps(arm.sample()))
mac=identity()
dev=port()
require(mac=='02:00:00:00:00:03' and 'GROUP003' in dev.name, "identity")
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),mac,dev)
rclpy.init()
s=Station()
try:
    s.require_off_dock()
    s.ready()
    with (ROOT/'keyboard.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        arm=Arm(dev)
        try:
            config=load_config(mac,dev,arm)
            bounds={i:(arm.read(i,52,4)+8,arm.read(i,48,4)-8) for i in IDS}
            operate(arm,s,bounds)
        except BaseException:
            if arm.motion_started:lock_positions(arm)
            print("last",json.dumps(arm.sample()))
            raise
        finally:arm.port.closePort()
finally:
    s.node.destroy_node()
    rclpy.try_shutdown()
```

## 12 月 15 日夹爪点动 B 与采样

```python
from bottle_pick import *
from arm_control import lock_positions
import datetime
def require(ok,why):
    if not ok:raise RuntimeError(why)
def operate(arm,station,bounds):
    reference=[3075,2177,2144,2633,4007]
    def read(enabled,expected,max_difference=4):
        station.verify()
        v=arm.sample(require_torque=enabled)
        check_supply(v)
        for i,ref in zip(IDS,expected):
            m=v[i]
            require(m["torque"]==int(enabled) and bounds[i][0]<=m["pos"]<=bounds[i][1],("state",i,m))
            require(abs(m["pos"]-ref)<=max_difference and abs(m["goal"]-m["pos"])<=12,("drift",i,m))
        return v
    for j in range(8):
        v=read(True,reference)
        time.sleep(.08)
    print("before",json.dumps(v))
    require(arm.read(15,102,2)==65,'jaw current')
    require(abs(v[15]['current_ticks'])<=5 and v[15]['goal']==4007 and abs(v[15]['pos']-4007)<=1,"initial state")
    initial=v[15]['pos']
    base_sample=arm.sample
    samples=[]
    def sampling(*args,**kw):
        data=base_sample(*args,**kw)
        check_supply(data)
        m=data[15]
        samples.append([m['pos'],m['current_ticks']])
        require(abs(m['current_ticks'])<26 and initial-30<=m['pos']<=initial+3,'stop jaw')
        require(all(abs(data[i]['pos']-reference[i-11])<=5 for i in range(11,15)),'arm changed')
        return data
    try:
        arm.sample=sampling
        guided_jog(arm,station,bounds,15,-24)
        reference[-1]=initial-24
        for j in range(5):
            v=read(True,reference,6)
            time.sleep(.07)
    finally:
        arm.sample=base_sample
        print('jaw_samples',json.dumps(samples))
    print("end",json.dumps(arm.sample()))
mac=identity()
dev=port()
require(mac=='02:00:00:00:00:03' and 'GROUP003' in dev.name, "identity")
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),mac,dev)
rclpy.init()
s=Station()
try:
    s.require_off_dock()
    s.ready()
    with (ROOT/'keyboard.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        arm=Arm(dev)
        try:
            config=load_config(mac,dev,arm)
            bounds={i:(arm.read(i,52,4)+8,arm.read(i,48,4)-8) for i in IDS}
            operate(arm,s,bounds)
        except BaseException:
            if arm.motion_started:lock_positions(arm)
            print("last",json.dumps(arm.sample()))
            raise
        finally:arm.port.closePort()
finally:
    s.node.destroy_node()
    rclpy.try_shutdown()
```
