#!/usr/bin/env python3
"""Read-only ROS/TF/serial acceptance, with narrowly scoped service repair."""
import os,sys,time,json,math,subprocess,argparse,datetime,importlib.util
from pathlib import Path
from tb4.paths import ROOT

def measure(name,details,ok,fix):return dict(item=name,ok=bool(ok),details=details,fix=fix)
def continuous(samples,max_age,now):
 progress=[]
 for arrival,stamp in samples:
  if not math.isfinite(stamp) or stamp<=0:return False
  if progress and stamp<progress[-1][1]:return False
  if not progress or stamp>progress[-1][1]:progress.append((arrival,stamp))
 return len(progress)>=2 and now-progress[-1][0]<max_age
def main():
 p=argparse.ArgumentParser();p.add_argument('--seconds',type=int,default=20);p.add_argument('--repair',action='store_true');p.add_argument('--arm',action='store_true');a=p.parse_args()
 out=[];folder=ROOT/'reports';folder.mkdir(exist_ok=True)
 def report(name,ok,detail,fix='无需处理'):
  v=measure(name,detail,ok,fix);out.append(v);print(('【通过】' if ok else '【待处理】')+name+'：'+str(detail),flush=True)
  if not ok:print('  处理：'+fix,flush=True)
 print('【说明】本检查不发速度、不使能机械臂，不修改ROS域或底盘保护。',flush=True)
 for unit in ['turtlebot4.service','discovery.service']:
  enabled=subprocess.run(['systemctl','is-enabled',unit],capture_output=True,text=True).stdout.strip()
  active=subprocess.run(['systemctl','is-active',unit],capture_output=True,text=True).stdout.strip()
  # Do not activate a discovery server in a factory Simple Discovery setup.
  relevant=unit!='discovery.service' or bool(os.getenv('ROS_DISCOVERY_SERVER'))
  if a.repair and relevant and enabled=='enabled' and active!='active':
   r=subprocess.run(['sudo','-n','systemctl','start',unit],capture_output=True,text=True)
   active=subprocess.run(['systemctl','is-active',unit],capture_output=True,text=True).stdout.strip()
  if relevant:report(unit,active=='active',active,'确认供电后执行 sudo systemctl start '+unit+'；不要盲目循环重启。')
 try:
  import rclpy
  from rclpy.node import Node
  from rclpy.qos import qos_profile_sensor_data
  from sensor_msgs.msg import LaserScan,BatteryState,Image,CompressedImage
  from nav_msgs.msg import Odometry
  from irobot_create_msgs.msg import DockStatus,WheelStatus,HazardDetectionVector
  from tf2_ros import Buffer,TransformListener
  from rcl_interfaces.srv import GetParameters,SetParameters
  from rcl_interfaces.msg import Parameter,ParameterValue
 except ImportError as e:
  report('ROS依赖',False,str(e),'运行 bash ~/tb4_start/prepare.sh --install；先确认官方Humble镜像。');finish(out,folder);return 2
 rclpy.init();n=Node('newcomer_health_'+str(os.getpid()));data={};seen={};subscriptions=[]
 tf=Buffer();listener=TransformListener(tf,n)
 def cb(key,msg):
  if hasattr(msg,'header'):s=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
  else:s=float('nan')
  seen.setdefault(key,[]).append((time.monotonic(),s));data[key]=msg
 kinds=[('雷达','/scan',LaserScan,1),('里程计','/odom',Odometry,1),('电量','/battery_state',BatteryState,12),('停靠','/dock_status',DockStatus,5),('车轮','/wheel_status',WheelStatus,5),('危险状态','/hazard_detection',HazardDetectionVector,2)]
 for key,topic,kind,age in kinds:subscriptions.append(n.create_subscription(kind,topic,lambda m,k=key:cb(k,m),qos_profile_sensor_data))
 end=time.monotonic()+3
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.04)
 topics=dict(n.get_topic_names_and_types());camera=None
 for name,types in sorted(topics.items(),key=lambda x:('preview' not in x[0],len(x[0]))):
  # The ROS graph can include image topics that only have subscribers.
  if 'depth' in name or n.count_publishers(name)==0:continue
  for kind in [CompressedImage,Image]:
   typ='sensor_msgs/msg/'+kind.__name__
   if typ in types:camera=name;subscriptions.append(n.create_subscription(kind,name,lambda m:cb('相机',m),qos_profile_sensor_data));break
  if camera:break
 if a.repair:
  try:
   c=n.create_client(GetParameters,'/robot_state/get_parameters');req=GetParameters.Request();req.names=['publish_hazard_msgs','hazards_pub_fixed_period_ms']
   if c.wait_for_service(timeout_sec=2):
    f=c.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=2)
    if f.done() and f.result():
     v=f.result().values
     if v[0].bool_value and v[1].type==2 and not 0<v[1].integer_value<=250:
      sc=n.create_client(SetParameters,'/robot_state/set_parameters');q=SetParameters.Request();q.parameters=[Parameter(name='hazards_pub_fixed_period_ms',value=ParameterValue(type=2,integer_value=250))]
      if sc.wait_for_service(timeout_sec=2):
       sf=sc.call_async(q);rclpy.spin_until_future_complete(n,sf,timeout_sec=2);print('【复核】已请求周期危险状态，下面仍需看到真实新消息。',flush=True)
  except Exception as e:print('【提示】无法自动设置周期状态：'+str(e),flush=True)
 print('【检测】采集实时消息，逐项通过就立即输出。',flush=True)
 passed=set();end=time.monotonic()+max(8,min(a.seconds,60))
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.04);now=time.monotonic()
  for key,topic,kind,age in kinds:
   if key not in passed and continuous(seen.get(key,[]),age,now):print('【收到连续新数据】'+key+' '+topic,flush=True);passed.add(key)
 now=time.monotonic()
 try:
  for key,topic,kind,age in kinds:
   m=data.get(key);valid=continuous(seen.get(key,[]),age,now);detail='新消息 '+str(len(seen.get(key,[])))+' 条'
   if valid and key=='雷达':
    count=sum(math.isfinite(r) and m.range_min<r<m.range_max for r in m.ranges);valid=count>=10;detail+='，有效回波 '+str(count)
   if valid and key=='里程计':valid=all(math.isfinite(v) for v in [m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x]);detail+='，速度 '+str(round(m.twist.twist.linear.x,4))
   if valid and key=='电量':valid=math.isfinite(m.percentage) and 0<=m.percentage<=1;detail+='，电量 '+str(round(m.percentage*100,1))+'%'
   if valid and key=='停靠':detail+='，在座='+str(m.is_docked)
   if valid and key=='危险状态':detail+='，事件数='+str(len(m.detections))
   report(key+'数据',valid,detail,'检查该传感器供电和USB；若所有Create3数据都缺失，检查USB网络192.168.186.2及出厂DDS设置。详见手册故障对照。')
  print('【环境】'+json.dumps({k:os.getenv(k) for k in ['ROS_DISTRO','ROS_DOMAIN_ID','RMW_IMPLEMENTATION','ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE']},ensure_ascii=False),flush=True)
  print('【实际节点】'+str(n.get_node_names_and_namespaces()),flush=True)
  for key in ['雷达','里程计']:
   if key in data and seen.get(key):
    age=n.get_clock().now().nanoseconds/1e9-seen[key][-1][1]
    report(key+'时钟',abs(age)<3,round(age,3),'底盘与树莓派时钟不同步；按手册时钟章节处理，暂不建图。')
  cm=data.get('相机');valid=continuous(seen.get('相机',[]),3,now) and bool(cm and len(cm.data))
  report('相机图像',valid,(camera+'，新帧 '+str(len(seen.get('相机',[])))+' 条') if camera else '未发现正在发布的图像话题','检查OAK-D USB与驱动；在充电座上相机可能休眠，离座后再测。不为唤醒相机自动移动车。')
  for parent,child in [('odom','base_link'),('base_link',data['雷达'].header.frame_id if '雷达' in data else 'rplidar_link')]:
   try:
    transform=tf.lookup_transform(parent,child,rclpy.time.Time());valid=True
    if parent=='odom':
     stamp=transform.header.stamp.sec+transform.header.stamp.nanosec/1e9
     valid=stamp>0 and abs(n.get_clock().now().nanoseconds/1e9-stamp)<2
   except Exception:valid=False
   report('TF '+parent+' → '+child,valid,'已连接' if valid else '未连接','检查robot_state_publisher和Create3 odom TF发布；保留现有安全参数。')
  for pkg in ['turtlebot4_navigation','slam_toolbox','nav2_map_server']:
   s=subprocess.run(['ros2','pkg','prefix',pkg],capture_output=True,text=True,timeout=6)
   report('软件包 '+pkg,s.returncode==0,s.stdout.strip() or '未安装','执行 bash ~/tb4_start/prepare.sh --install')
  web_ready=all(importlib.util.find_spec(pkg) is not None for pkg in ('cv2','numpy'))
  report('车载网页依赖',web_ready,'OpenCV 和 NumPy','执行 bash ~/tb4_start/prepare.sh --install')
  if '停靠' in data:print('【行驶判定】'+('仍在充电座，禁止行驶。检测通过与允许行驶是两件事。' if data['停靠'].is_docked else '已离座；移动还需键盘控制器再次检查危险、余量和电量。'),flush=True)
  ports=list(Path('/dev/serial/by-id').glob('*'))
  print('【串口清单】'+', '.join(p.name for p in ports),flush=True)
  if a.arm:arm_check(ports,report)
  else:print('【未执行】机械臂总线检测；确认型号与独立电源后加 --arm。仅USB出现不代表机械臂可用。',flush=True)
 finally:n.destroy_node();rclpy.shutdown();finish(out,folder)
 return 0 if all(x['ok'] for x in out) else 2

def arm_check(ports,report):
 candidates=[p for p in ports if 'FTDI' in p.name]
 if len(candidates)!=1:report('机械臂',False,'FTDI数量不是1','核对机械臂USB数据线，保留雷达连接；不要猜ttyUSB编号。');return
 p=str(candidates[0]);occupied=subprocess.run(['fuser',p],capture_output=True)
 if occupied.returncode!=1:report('机械臂串口',False,'串口被占用或占用状态不明','停止当前机械臂控制程序后再检测，不与另一驱动抢占。');return
 try:from dynamixel_sdk import PortHandler,PacketHandler
 except ImportError:report('机械臂SDK',False,'未安装','执行prepare.sh --install');return
 port=PortHandler(p);packet=PacketHandler(2.0)
 try:
  not port.setBaudRate(1000000)
  for i in range(11,16):
   model,result,error=packet.ping(port,i)
   report('舵机 '+str(i),result==0 and error==0,dict(model=model,result=result,error=error),'检查独立供电、三芯线和实际ID/波特率。本项按X52的11至15及1Mbps检查，不自动改ID。')
 finally:port.closePort()

def finish(results,folder):
 stem=datetime.datetime.now().strftime('%Y%m%d_%H%M%S');p=folder/(stem+'.json');p.write_text(json.dumps(results,ensure_ascii=False,indent=2));print('【报告】'+str(p),flush=True)
if __name__=='__main__':raise SystemExit(main())

