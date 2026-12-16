from arm_control import Arm, Station, identity, port, ROOT, load_config, IDS
import time,datetime,fcntl,rclpy,json
from pathlib import Path
assert identity()=='02:00:00:00:00:03' and port().name=='usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0'
rclpy.init()
s=Station()
try:
 s.ready()
 with (ROOT/'keyboard.lock').open('a') as l:
  fcntl.flock(l,fcntl.LOCK_EX|fcntl.LOCK_NB)
  a=Arm(port())
  try:
   c=load_config(identity(),port(),a)
   print('utc',datetime.datetime.now(datetime.timezone.utc).isoformat(),'recorded_route',bool(c.get('recovery')),flush=True)
   from arm_control import recorded_home
   from arm_home_scene import create_checker
   s.verify()
   state=a.sample()
   print(json.dumps(state))
   for i in [11,12,13,14]:
    lo,hi=c['limits'][str(i)]
    print(i,'gap degrees',round(max(lo-state[i]['pos'],state[i]['pos']-hi,0)*360/4096,2))
   try:
    recorded_home(a,s,c,apply=False)
   except RuntimeError as e:
    print('saved route:',e)
    try: create_checker(ROOT,c,a,s)
    except RuntimeError as why: print('planning:',why)
  finally:
   a.port.closePort()
finally:
 s.node.destroy_node()
 rclpy.try_shutdown()
