#!/usr/bin/env python3
"""原厂 TurtleBot4 独立手控。check/prepare 模式不会创建速度发布器。"""
import argparse,fcntl,json,math,os,queue,sys,threading,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from native_keyboard_policy import (
    BATTERY_LOW_HINT, SourceFreshness, backup_limit_only, base_problem,
    key_velocity, obstacle_problem,
)
import rclpy,tf2_ros
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan,BatteryState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from irobot_create_msgs.msg import WheelStatus,HazardDetection,HazardDetectionVector,DockStatus
from rcl_interfaces.srv import GetParameters,SetParameters
from rcl_interfaces.msg import Parameter,ParameterValue

HAZARD_NAMES = {
    getattr(HazardDetection, name): name
    for name in dir(HazardDetection)
    if name.isupper() and isinstance(getattr(HazardDetection, name), int)
}


def emit(text,**data):print(json.dumps(dict(text=text,**data),ensure_ascii=False,allow_nan=False),flush=True)

class NativeProbe:
    def __init__(self,start_wait=16):
        self.start_wait=start_wait
        self.n=rclpy.create_node('native_keyboard22_'+str(os.getpid()));self.values={};self.seen={};self.stamps={};self.scan=None;self.fresh=SourceFreshness()
        self.tf=tf2_ros.Buffer();self.listener=tf2_ros.TransformListener(self.tf,self.n)
        for name,topic,cls in [('scan','/scan',LaserScan),('odom','/odom',Odometry),('battery','/battery_state',BatteryState),('dock','/dock_status',DockStatus),('wheels','/wheel_status',WheelStatus),('hazards','/hazard_detection',HazardDetectionVector)]:
            self.n.create_subscription(cls,topic,lambda m,k=name:self.callback(k,m),qos_profile_sensor_data)
    def callback(self,name,m):
        now=time.monotonic();stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9;self.fresh.observe(name,stamp,now);self.seen[name]=now;self.stamps[name]=stamp
        if name=='scan':
            self.scan=m;self.values[name]=dict(valid_returns=sum(math.isfinite(v) and m.range_min<=v<=m.range_max for v in m.ranges),frame=m.header.frame_id)
        elif name=='odom':self.values[name]=dict(linear=m.twist.twist.linear.x,angular=m.twist.twist.angular.z)
        elif name=='battery':self.values[name]=dict(percent=m.percentage*100 if math.isfinite(m.percentage) else None,voltage=m.voltage if math.isfinite(m.voltage) else None)
        elif name=='dock':self.values[name]=dict(docked=bool(m.is_docked))
        elif name=='wheels':self.values[name]=dict(enabled=bool(m.wheels_enabled))
        elif name=='hazards':
            self.values[name] = dict(
                count=len(m.detections),
                types=[int(event.type) for event in m.detections],
                events=[
                    dict(type=int(event.type),
                         name=HAZARD_NAMES.get(event.type, 'UNKNOWN'),
                         sensor=event.header.frame_id)
                    for event in m.detections
                ],
            )
    def parameters(self,node,names):
        c=self.n.create_client(GetParameters,'/'+node+'/get_parameters')
        try:
            end=time.monotonic()+self.start_wait
            while not c.wait_for_service(timeout_sec=2):
                emit('正在等待底盘连接：'+node)
                rclpy.spin_once(self.n,timeout_sec=.1)
                if time.monotonic()>=end:raise RuntimeError(node+'参数服务未连接')
            r=GetParameters.Request();r.names=names;f=c.call_async(r);rclpy.spin_until_future_complete(self.n,f,timeout_sec=3)
            if not f.done() or f.result() is None:raise RuntimeError(node+'参数读取超时')
            result={}
            for k,v in zip(names,f.result().values):
                result[k]={1:v.bool_value,2:v.integer_value,3:v.double_value,4:v.string_value}.get(v.type)
            return result
        finally:self.n.destroy_client(c)
    def configure_periodic_hazards(self):
        p=self.parameters('robot_state',['publish_hazard_msgs','hazards_pub_fixed_period_ms']);emit('底盘状态发布配置',settings=p)
        if p['publish_hazard_msgs'] is not True:raise RuntimeError('危险状态发布被关闭；本工具不自动覆盖此配置')
        if p['hazards_pub_fixed_period_ms'] is None:raise RuntimeError('当前固件不支持周期性危险状态，请升级适配后再用')
        if 0<p['hazards_pub_fixed_period_ms']<=250:return
        c=self.n.create_client(SetParameters,'/robot_state/set_parameters')
        try:
            if not c.wait_for_service(timeout_sec=3):raise RuntimeError('状态发布设置服务未连接')
            r=SetParameters.Request();r.parameters=[Parameter(name='hazards_pub_fixed_period_ms',value=ParameterValue(type=2,integer_value=250))]
            f=c.call_async(r);rclpy.spin_until_future_complete(self.n,f,timeout_sec=3)
            if not f.done() or not f.result() or not all(x.successful for x in f.result().results):raise RuntimeError('周期性危险状态设置未通过')
            emit('已请求每250毫秒发布危险状态；还将验证真实消息，不修改底盘安全保护')
        finally:self.n.destroy_client(c)
    def points(self):
        if self.scan is None:raise RuntimeError('没有雷达数据')
        t=self.tf.lookup_transform('base_link',self.scan.header.frame_id,rclpy.time.Time()).transform;q=t.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return [(r*math.cos(self.scan.angle_min+i*self.scan.angle_increment+yaw)+t.translation.x,r*math.sin(self.scan.angle_min+i*self.scan.angle_increment+yaw)+t.translation.y) for i,r in enumerate(self.scan.ranges) if math.isfinite(r) and self.scan.range_min<=r<=self.scan.range_max]
    def readiness(self, command=None):
        issue=base_problem(self.values,self.fresh,time.monotonic(),command)
        if issue:return issue
        age=self.n.get_clock().now().nanoseconds/1e9-self.stamps.get('scan',0)
        if not -.3<age<.7:return '雷达原始采样时间过期或时钟异常'
        try:self.points()
        except Exception:return '雷达到底盘的静态坐标变换未就绪'
        return None
    def preflight(self,seconds):
        end=time.monotonic()+seconds;reported=set();labels=dict(scan='雷达',odom='里程计',battery='电量',dock='停靠状态',wheels='车轮状态',hazards='危险状态')
        while time.monotonic()<end:
            rclpy.spin_once(self.n,timeout_sec=.05)
            for name,label in labels.items():
                if name not in reported and self.fresh.problem(name,time.monotonic(),dict(scan=.7,odom=.7,battery=12,dock=2.5,wheels=2.5,hazards=1)[name],clock_offset_check=name!='scan') is None:
                    emit(label+'：已收到持续更新的真实数据',data=self.values[name]);reported.add(name)
            if len(reported)==6:
                issue=self.readiness()
                if issue is None or issue in ('仍在充电座上，请先手动离座','底盘轮子未使能','底盘正在报告危险事件',BATTERY_LOW_HINT):break
        offsets={k:round(time.time()-v,2) for k,v in self.stamps.items()}
        if abs(offsets.get('odom',0))>3:emit('底盘与树莓派时钟未同步：手动控制按到达时间和源时间戳推进共同核验；建图/导航前必须修复时钟',clock_offsets_sec=offsets)
        issue=self.readiness()
        odom=self.values.get('odom',{})
        if issue is None and any(not math.isfinite(odom.get(k,float('nan'))) or abs(odom.get(k,1))>.01 for k in ('linear','angular')):issue='底盘正在运动，先停止其他控制器'
        reverse_limited = issue is None and backup_limit_only(self.values.get('hazards', {}))
        result = issue or ('手动控制前置条件通过（后退限位，仍可前进或转向）'
                           if reverse_limited else '手动控制前置条件通过')
        emit('检测结果：'+result,values=self.values,ready=issue is None)
        return issue is None

def main():
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['check','prepare','drive']);p.add_argument('--arm-stowed',action='store_true');p.add_argument('--wait-ready',action='store_true');p.add_argument('--wait',type=float,default=16);a=p.parse_args()
    identity=json.loads((Path(__file__).parent/'identity.json').read_text());actual=Path('/sys/class/net/wlan0/address').read_text().strip()
    if actual!=identity['wlan_mac']:raise RuntimeError('设备身份与首次部署记录不同，拒绝控制')
    if os.environ.get('ROS_DOMAIN_ID','0')!=identity['domain']:raise RuntimeError('ROS域与部署记录不同，请复核出厂配置')
    if a.mode=='drive' and not a.arm_stowed:raise RuntimeError('请确认机械臂收在车身轮廓内，再加 --arm-stowed；否则只能检测')
    rclpy.init();probe=NativeProbe(max(6,min(a.wait,60)));pub=None;lock=None;executor=None;spinner=None
    inbox=queue.Queue();input_closed=threading.Event()
    if a.mode=='drive':
        def reader():
            try:
                for line in sys.stdin:
                    try:
                        item=json.loads(line);inbox.put(item)
                        if item.get('key')=='q':input_closed.set();break
                    except ValueError:pass
            finally:input_closed.set()
        threading.Thread(target=reader,daemon=True).start()
    try:
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(probe.n,timeout_sec=.1)
        settings=probe.parameters('motion_control',['safety_override','wheels_stop_threshold_sec']);emit('底盘保护设置',settings=settings)
        if settings['safety_override']!='none':raise RuntimeError('底盘安全保护被覆盖；请先恢复none')
        timeout=settings['wheels_stop_threshold_sec']
        if not isinstance(timeout,(float,int)) or not 0<timeout<=.5:raise RuntimeError('底盘速度超时停车未通过')
        if a.mode in ('prepare','drive'):probe.configure_periodic_hazards()
        ready=probe.preflight(max(6,min(a.wait,60)))
        if a.mode!='drive':return 0 if ready else 2
        if not ready and a.wait_ready:
            last_message='';next_report=0
            while not input_closed.is_set():
                rclpy.spin_once(probe.n,timeout_sec=.05)
                issue=probe.readiness();v=probe.values.get('odom',{})
                if issue is None and (abs(v.get('linear',1))>.01 or abs(v.get('angular',1))>.01):issue='底盘正在运动，先停止其他控制器'
                if issue is None:ready=True;break
                if issue!=last_message or time.monotonic()>next_report:
                    emit('等待就绪（不发速度）：'+issue,battery=probe.values.get('battery',{}).get('percent'));last_message=issue;next_report=time.monotonic()+5
        if input_closed.is_set():return 0
        if not ready:return 2
        while not inbox.empty():
            if inbox.get().get('key')=='q':return 0
        lock=open(str(Path(__file__).parent/'keyboard.lock'),'a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        pub=probe.n.create_publisher(Twist,'/cmd_vel',10)
        if not probe.n.get_subscriptions_info_by_topic('/cmd_vel'):raise RuntimeError('底盘速度订阅未连接')
        # Sensor input exceeds 60 callbacks/sec. A single spin_once followed
        # by the 30-ms control delay cannot keep up; drain sensor callbacks in
        # their own executor while the control loop keeps a bounded cadence.
        executor=SingleThreadedExecutor();executor.add_node(probe.n)
        spinner=threading.Thread(target=executor.spin,daemon=True);spinner.start()
        origin=time.monotonic();emit('键盘就绪：W前进 S后退 A左转 D右转；空格停，Q退出。松键0.28秒停止。',kind='ready',origin=origin)
        last_input=origin;last_key=0;key=' ';last_report='';next_status=0
        while rclpy.ok():
            now=time.monotonic()
            while not inbox.empty():
                item=inbox.get();age=now-(origin+float(item.get('elapsed',-100)))
                if item.get('key')=='q':key='q';break
                if not -.1<=age<.5:continue
                last_input=now
                if 'key' in item:key=item['key'];last_key=now
            if key=='q' or input_closed.is_set() or now-last_input>2:break
            linear,angular=key_velocity(key,last_key,now);issue=probe.readiness((linear,angular))
            if not issue and (linear or angular):
                try:issue=obstacle_problem(probe.points(),linear,angular)
                except Exception:issue='雷达坐标变换失败'
            if issue:linear=angular=0.
            text=issue or ('行驶中' if linear or angular else '停车，等待按键')
            charge = probe.values.get('battery', {}).get('percent')
            status = {'battery': round(charge, 1) if charge is not None else None}
            events = probe.values.get('hazards', {}).get('events', [])
            if events:
                status['hazards'] = events
            report_key = (text, events)
            if report_key != last_report or now > next_status:
                emit(text, **status)
                last_report = report_key
                next_status = now + 3
            msg=Twist();msg.linear.x=linear;msg.angular.z=angular;pub.publish(msg);time.sleep(.03)
        return 0
    finally:
        if pub is not None:
            for _ in range(12):pub.publish(Twist());time.sleep(.025)
            emit('已发送停车指令',odometry=probe.values.get('odom'))
        if executor is not None:executor.shutdown(timeout_sec=2)
        if spinner is not None:spinner.join(timeout=2)
        probe.n.destroy_node();rclpy.try_shutdown()
        if lock:lock.close()

if __name__=='__main__':
    try:raise SystemExit(main())
    except KeyboardInterrupt:raise SystemExit(130)
    except Exception as e:emit('未执行或已停止：'+str(e),error=True);raise SystemExit(2)
