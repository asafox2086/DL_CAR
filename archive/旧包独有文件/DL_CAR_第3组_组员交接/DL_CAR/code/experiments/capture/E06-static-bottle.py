import time,json,math,rclpy,datetime
from bottle_mission import MissionDrive,stationary_bottle,verify_identity
from bottle_localize import BottleObserver,timestamp
from pathlib import Path
verify_identity()
assert Path('/sys/class/net/wlan0/address').read_text().strip()=='02:00:00:00:00:03'
rclpy.init()
drive=MissionDrive()
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),'stationary only',flush=True)
try:
 assert drive.publisher is None
 drive.prepare(False)
 drive.verify_stopped()
 obs=BottleObserver(drive.n,drive.tf,depth_only=True)
 deadline=time.monotonic()+12
 target=None
 while time.monotonic()<deadline:
  drive.pump()
  target=obs.confirmed(require_depth=True,tolerance=.018)
  if target:break
  time.sleep(.04)
 if not target:raise RuntimeError(obs.problem or 'no confirmed depth')
 print('depth',json.dumps(target),flush=True)
 print('target_in_mission_window',.275<=target['x']<=.325 and abs(target['y'])<=.075,flush=True)
 counts={}
 def sample():
  pts=original()
  stamp=timestamp(drive.scan)
  valid=[(x,y) for x,y in pts if x>.244 and abs(x-target['x'])<.043 and abs(y-target['y'])<.042]
  counts[stamp]=len(valid)
  return pts
 original=drive.points
 drive.points=sample
 try:
  stationary_bottle(drive,target)
  print('stationary_bottle PASS')
 finally:print('matches',json.dumps(counts),flush=True)
except Exception as e:
 print('stationary check stopped',str(e),flush=True)
finally:
 print('no velocity publisher',drive.publisher is None)
 drive.n.destroy_node()
 rclpy.try_shutdown()
