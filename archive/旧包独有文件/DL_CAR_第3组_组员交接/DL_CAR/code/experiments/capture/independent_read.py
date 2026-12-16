import time,os,sys,json,fcntl,subprocess,datetime
from pathlib import Path
from dynamixel_sdk import PortHandler,PacketHandler
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import BatteryState,LaserScan,Image
from nav_msgs.msg import Odometry
from irobot_create_msgs.msg import DockStatus,HazardDetectionVector
from std_msgs.msg import String
from rgbd_check import TOPICS
mac=Path('/sys/class/net/wlan0/address').read_text().strip()
if mac!='02:00:00:00:00:03' or not os.getenv('EXPECTED_ROS_DOMAIN_ID') or os.getenv('ROS_DOMAIN_ID')!=os.environ['EXPECTED_ROS_DOMAIN_ID']:raise SystemExit('identity')
now=lambda:datetime.datetime.now(datetime.timezone.utc).isoformat()
out={'utc':now(),'mac':mac,'ros':{},'arm':[]}
rclpy.init()
n=rclpy.create_node('group3_diagnostic_only')
def watch(cls,topic,key,transform):
 def recv(m):
  v=out['ros'].setdefault(key,{'samples':0})
  v['samples']+=1
  v['last']=transform(m)
 n.create_subscription(cls,topic,recv,qos)
watch(DockStatus,'/dock_status','dock',lambda m:m.is_docked)
watch(HazardDetectionVector,'/hazard_detection','hazards',lambda m:[x.header.frame_id for x in m.detections])
watch(BatteryState,'/battery_state','battery',lambda m:[round(m.percentage*100,1),round(m.voltage,2),int(m.power_supply_status)])
watch(Odometry,'/odom','odom',lambda m:[m.twist.twist.linear.x,m.twist.twist.angular.z])
watch(LaserScan,'/scan','scan',lambda m:len(m.ranges))
for k in ['rgb','depth']:watch(*TOPICS[k],k,lambda m:[m.width,m.height])
watch(String,'/atlas/yolo/detections','atlas',lambda m:len(m.data))
def spin(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
spin(3)
out['map_publishers']=n.count_publishers('/map')
print('base',out['ros'],flush=True)
try:
 with open('keyboard.lock','a') as lock:
  fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
  dev=Path('/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0')
  if not dev.exists() or subprocess.run(['fuser',str(dev)],capture_output=True).returncode!=1: raise RuntimeError('FTDI unavailable')
  p=PortHandler(str(dev));h=PacketHandler(2.0)
  if not p.setBaudRate(1000000):raise RuntimeError('open failed')
  try:
   fcntl.flock(p.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
   for r in range(3):
    row={}
    for i in range(11,16):
     model,rc,err=h.ping(p,i)
     row[i]=[model,rc,err]
     if (model,rc,err)==(1020,0,0):
      row[i].append(list(h.read2ByteTxRx(p,i,144)))
    out['arm'].append(row)
    spin(.5)
  finally:p.closePort()
except Exception as e:out['error']=str(e)
spin(1)
n.destroy_node();rclpy.shutdown()
out['end']=now()
print(json.dumps(out,ensure_ascii=False))
