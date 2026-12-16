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
   rows=[]
   for k in range(48):
    s.verify()
    rows.append(a.sample(require_torque=True))
    time.sleep(.09)
   V=[min(m['voltage'] for m in r.values()) for r in rows]
   print('min_volt',min(V),'under_11V',sum(t<11 for t in V),'samples',len(V),'stationary',True)
   for i in IDS:
    u=[r[i] for r in rows]
    pos=u[-1]['pos']
    lo,hi=c['limits'][str(i)]
    print(i,'pos_range',min(x['pos'] for x in u),max(x['pos'] for x in u),'goal',u[-1]['goal'],'current_peak',max(abs(x['current_ticks']) for x in u),'min_V',min(x['voltage'] for x in u),'temp',u[-1]['temp'],'verified_band',[lo,hi],'gap_degrees' if i<15 else 'multi_turn',round(360*max(lo-pos,pos-hi,0)/4096,2) if i<15 else 'n/a',flush=True)
  finally:
   a.port.closePort()
finally:
 s.node.destroy_node()
 rclpy.try_shutdown()
