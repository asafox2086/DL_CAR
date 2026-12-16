import arm_control as c, time, fcntl, json, datetime
from irobot_create_msgs.msg import DockStatus
from rclpy.qos import qos_profile_sensor_data
class StationLog(c.Station):
 def __init__(self):
  self.count=0
  self.cmd_count=0
  self.ages=[]
  self.speed=[]
  self.dock=None
  super().__init__()
  self.node.create_subscription(DockStatus,'/dock_status',lambda m:setattr(self,'dock',m.is_docked),qos_profile_sensor_data)
 def on_odom(self,msg):
  super().on_odom(msg)
  self.count+=1
  self.ages.append((self.node.get_clock().now().nanoseconds-msg.header.stamp.sec*1000000000-msg.header.stamp.nanosec)/1e9)
  self.speed.append(max(abs(msg.twist.twist.linear.x),abs(msg.twist.twist.angular.z)))
 def on_command(self,msg):
  super().on_command(msg)
  self.cmd_count+=1
mac=c.identity()
dev=c.port()
assert mac=='02:00:00:00:00:03' and 'GROUP003' in dev.name
c.rclpy.init()
s=StationLog()
report={'time':datetime.datetime.now(datetime.timezone.utc).isoformat(),'mac':mac,'dev':str(dev),'failed':[]}
try:
 with (c.ROOT/'keyboard.lock').open('a') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  s.ready()
  a=c.Arm(dev)
  try:
   config=c.load_config(mac,dev,a)
   report['home']=config['home']
   report['recovery']=bool(config.get('recovery'))
   report['present']={k:(c.ROOT/k).is_file() for k in ('arm_planning_calibration.json','bottle_pick_draft.json','bottle_pick_profile.json','mission_arm.json','mission_accepted.json','mission_zones.json')}
   period=[]
   end=time.monotonic()+12
   while time.monotonic()<end:
    t=time.monotonic()
    try:s.verify()
    except RuntimeError as e:report['failed'].append(dict(age=None if s.odom is None else t-s.odom[0],v=None if s.odom is None else s.odom[1],command_age=t-s.commanded))
    state=a.sample()
    if any(m['torque'] for m in state.values()):break
    time.sleep(.035)
    period.append(time.monotonic()-t)
   report.update(last=state,samples=len(period),max_period=max(period or [0]),docked=s.dock,odom=s.count,cmd=s.cmd_count,max_odom_age=max(s.ages),max_speed=max(s.speed))
  finally:a.port.closePort()
finally:
 s.node.destroy_node()
 c.rclpy.try_shutdown()
 print(json.dumps(report))
