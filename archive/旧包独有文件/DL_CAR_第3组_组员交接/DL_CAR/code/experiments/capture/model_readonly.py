from pathlib import Path
import os, json, hashlib, time, importlib.util, datetime, re
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from ament_index_python.packages import get_packages_with_prefixes
import xml.etree.ElementTree as ET
config=json.loads(Path('arm_config.json').read_text())
assert Path('/sys/class/net/wlan0/address').read_text().strip()==config['mac']=='02:00:00:00:00:03'
assert config['serial']=='usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0'
assert Path('/dev/serial/by-id',config['serial']).exists()
print('time',datetime.datetime.now(datetime.timezone.utc).isoformat(),flush=True)
print('saved config',list(config.keys()),'home',config['home'],'route', 'recovery' in config, 'calibration', Path('arm_planning_calibration.json').exists(),flush=True)
print('packages', [k for k in get_packages_with_prefixes() if 'moveit' in k or 'manipulator' in k or 'turtlebot4_description' in k or 'create3_description' in k])
print('moveit_msgs',bool(importlib.util.find_spec('moveit_msgs')))
for name in ('arm_config.json*','*arm_planning_calibration*.json','*.srdf','*manipulator*.urdf*'):
 print(name, [str(t.relative_to(Path.home())) for t in Path.home().glob('**/'+name) if not set(t.parts)&{'.cache','.local','.ros'}][:15],flush=True)
rclpy.init()
n=rclpy.create_node("group3_model_audit")
models=[]
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(String,'/robot_description',lambda msg:models.append(msg.data),qos)
end=time.monotonic()+5
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.25)
print('services',[(s,ty) for s,ty in n.get_service_names_and_types() if any('GetPlanningScene' in t or 'GetStateValidity' in t for t in ty)])
print('description topics',[(s,ty) for s,ty in n.get_topic_names_and_types() if 'robot_description' in s])
print('nodes', [t for t in n.get_node_names() if re.search('move_group|arm|robot_state|manipulator',t)])
if models:
 d=models[-1]; root=ET.fromstring(d)
 print('model',root.get('name'),hashlib.sha256(d.encode()).hexdigest())
 links=root.findall('link')
 print('links',len(links),'joint_names', [j.get('name') for j in root.findall('joint') if j.get('type')!='fixed'])
 print('collision links',[l.get('name') for l in links if l.findall('collision')])
 print('sensor/arm links',[l.get('name') for l in links if re.search('arm|grip|manipulator|lidar|oak|camera|laser|claw|finger',l.get('name'),re.I)])
else:print('no live robot description')
n.destroy_node()
rclpy.shutdown()
