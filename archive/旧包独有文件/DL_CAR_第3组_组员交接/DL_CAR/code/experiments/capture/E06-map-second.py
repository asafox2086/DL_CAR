from bottle_mission import MissionDrive, verify_identity, rectangle
from mission_plan import BODY_CLEARANCE,local_to_world
import datetime, math, numpy as np, time, json, rclpy
from pathlib import Path
verify_identity()
assert Path('/sys/class/net/wlan0/address').read_text().strip()=='02:00:00:00:00:03'
out=Path('reports')/'live_grid_06_second'
out.mkdir(exist_ok=True)
rclpy.init()
d=MissionDrive()
try:
 assert d.publisher is None
 d.prepare(False)
 d.verify_stopped()
 initial=d.ready_map()
 print('actual start',initial,flush=True)
 area=rectangle((initial[0]-3,initial[1]-3,initial[0]+3,initial[1]+3))
 end=time.monotonic()+13
 samples=[]
 prev=None
 while time.monotonic()<end and len(samples)<3:
  d.pump()
  msg=d.grid
  if msg is None or prev is msg:
   time.sleep(.05)
   continue
  pose=d.pose()
  g=d.plan(area)
  prev=msg
  stamp=msg.header.stamp
  row,col=g.cell(pose)
  y,x=np.ogrid[:g.cells.shape[0],:g.cells.shape[1]]
  zone=((x-col)**2+(y-row)**2)*g.meta['res']**2<=BODY_CLEARANCE**2
  scan=d.points()
  inner=[(x,y) for x,y in scan if math.hypot(x,y)<.32]
  rec=dict(near_count=len(inner),min_laser_m=min(math.hypot(x,y) for x,y in scan),time=datetime.datetime.now(datetime.timezone.utc).isoformat(),stamp_ns=int(stamp.sec*1e9)+stamp.nanosec,pose=pose,meta=g.meta,area=area,safe=bool(g.safe(pose)),shape=g.cells.shape,center_value=int(g.cells[row,col]),n=int(zone.sum()),unknown=int((zone&(g.cells<0)).sum()),occupied=int((zone&(g.cells>20)).sum()),free=int((zone&g.free).sum()),scan_count=len(d.points()),motion_publisher=d.publisher is not None)
  if any(rec['stamp_ns']==q['stamp_ns'] for q in samples):continue
  try:
   depth=g.from_robot(pose)
   rec['reachable_cells']=int((depth>=0).sum())
   rec['patrol']=g.patrol_point(pose,[pose[:2]])
   if rec['patrol'] is not None:rec['next']=g.next_waypoint(pose,rec['patrol'])
  except RuntimeError as err:rec['block']=str(err)
  print(json.dumps(rec,ensure_ascii=False,default=float),flush=True)
  np.savez_compressed(out/('grid'+str(len(samples))+'.npz'),cells=g.cells,floor=g.floor)
  samples.append(rec)
  time.sleep(.17)
 if not samples:raise RuntimeError('no live grid')
 (out/'samples.json').write_text(json.dumps(samples,ensure_ascii=False,indent=2,default=float))
 print('unique maps',len(samples),'publisher',d.publisher is not None)
finally:
 d.n.destroy_node()
 rclpy.try_shutdown()
