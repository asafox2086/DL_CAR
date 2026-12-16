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
   import statistics
   start=time.monotonic()
   for block in range(4):
    b=[]
    for k in range(25):
     s.verify()
     b.append(a.sample(require_torque=True))
     time.sleep(.17)
    vm=[min(x[i]['voltage'] for i in IDS) for x in b]
    print(json.dumps(dict(elapsed_s=round(time.monotonic()-start,1),n=len(b),under11=sum(v<11 for v in vm),minimum=min(vm),voltage_min_med_max=[[min(z),statistics.median(z),max(z)] for z in ([x[i]['voltage'] for x in b] for i in IDS)],last_pos=[b[-1][i]['pos'] for i in IDS],last_current=[b[-1][i]['current_ticks'] for i in IDS],last_temp=[b[-1][i]['temp'] for i in IDS])),flush=True)
  finally:
   a.port.closePort()
finally:
 s.node.destroy_node()
 rclpy.try_shutdown()
