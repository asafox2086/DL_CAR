import rclpy,statistics,time,json
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
n=rclpy.create_node('g03_motion_inspection')
a=[];b=[]
def od(msg):
 v=msg.twist.twist
 a.append((time.monotonic(),abs(v.linear.x),abs(v.angular.z),n.get_clock().now().nanoseconds/1e9-msg.header.stamp.sec-msg.header.stamp.nanosec/1e9))
def cmd(msg):
 b.append([msg.linear.x,msg.angular.z])
n.create_subscription(Odometry,'/odom',od,qos_profile_sensor_data)
n.create_subscription(Twist,'/cmd_vel',cmd,qos_profile_sensor_data)
t=time.monotonic()+15
while time.monotonic()<t:rclpy.spin_once(n,timeout_sec=.05)
summary=dict(period_s=15,odom=len(a),cmd_vel=len(b),nonzero=[v for v in b if any(map(abs,v))][:5],cmd_sources=[p.node_name for p in n.get_publishers_info_by_topic('/cmd_vel')])
if len(a)>1:summary.update(max_gap_s=max(j[0]-i[0] for i,j in zip(a,a[1:])),max_abs_linear=max(i[1] for i in a),max_abs_angular=max(i[2] for i in a),max_age_s=max(i[3] for i in a),stale=sum(i[3]>.65 for i in a))
print(json.dumps(summary))
n.destroy_node()
rclpy.shutdown()
