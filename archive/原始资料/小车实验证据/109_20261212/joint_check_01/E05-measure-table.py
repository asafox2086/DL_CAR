from bottle_localize import *
from rgbd_check import image_data
from pathlib import Path
assert Path('/sys/class/net/wlan0/address').read_text().strip()=='e4:5f:01:cf:19:d6'
out=Path('reports')/('E05_table_'+str(time.time_ns()))
out.mkdir(exist_ok=False)
rclpy.init()
n=rclpy.create_node('g03_bottle_evidence')
tf=tf2_ros.Buffer()
lis=tf2_ros.TransformListener(tf,n)
obs=BottleObserver(n,tf,depth_only=True)
images=deque(maxlen=36)
sub=n.create_subscription(*TOPICS['rgb'],images.append,qos_profile_sensor_data)
log=[]
saved=0
def event(msg):
 global saved
 d=json.loads(msg.data)
 if d.get('status')!='ok':return
 stamp=d['source_stamp']
 ns=stamp['sec']*1000000000+stamp['nanosec']
 b=[i for i in d['detections'] if i['label']=='bottle' and i['confidence']>=.4]
 rec={k:d.get(k) for k in ('backend','model','source_stamp','latency_ms','round_trip_ms','frame_age_ms')}
 rec.update(bottles=b,ns=ns)
 log.append(rec)
 if len(b)!=1 or not obs.depths or len(obs.intrinsics)!=2:return
 depth=min(obs.depths,key=lambda m:abs(timestamp(m)-ns))
 dt=abs(timestamp(depth)-ns)/1e6
 rec.update(delta_ms=dt)
 if dt>80:return
 rgb=obs.intrinsics['rgb_info']
 info=obs.intrinsics['depth_info']
 pix=depth_m(depth)
 box=b[0]['bbox']
 x,y,r,h=box
 u,v=np.meshgrid(np.linspace(x+.25*(r-x),r-.25*(r-x),13),np.linspace(y+.2*(h-y),y+.61*(h-y),19))
 ud,vd=depth_pixels(u,v,rgb,info)
 ud=np.rint(ud).astype(int)
 vd=np.rint(vd).astype(int)
 keep=(ud>=0)&(vd>=0)&(ud<info.width)&(vd<info.height)
 z=pix[vd[keep],ud[keep]]
 rec.update(valid=int(((z>.19)&(z<3.5)).sum()))
 try:
  p,c=bottle_point(box,rgb,info,pix)
  rec.update(cluster=c,camera_xyz=p.tolist())
 except ValueError as e:rec.update(issue=str(e))
 matches=[i for i in images if timestamp(i)==ns]
 if matches and (saved==0 or saved<4 and 'cluster' in rec):
  m=matches[0]
  col=image_data(m,np.uint8,3)
  cv2.imwrite(str(out/f'{ns}.jpg'),col if m.encoding=='bgr8' else col[:,:,::-1])
  np.savez_compressed(out/f'{ns}.npz',depth=pix)
  saved+=1
sub2=n.create_subscription(String,'/atlas/yolo/detections', event,qos_profile_sensor_data)
deadline=time.monotonic()+20
res=None
while time.monotonic()<deadline and len(log)<42:
 rclpy.spin_once(n,timeout_sec=.05)
 if res is None:res=obs.confirmed(require_depth=True,tolerance=.018)
 if res and len(log)>=14:break
print('last_problem',obs.problem)
counts=[row['valid'] for row in log if 'valid' in row]
summary=dict(frames=len(log),bottle=sum(len(row['bottles'])==1 for row in log),paired=len(counts),sampled=247,min_valid_points=28,valid_min_med_max=[min(counts),statistics.median(counts),max(counts)] if counts else [],cluster_frames=sum('cluster' in row for row in log),saved=saved,confirmed=res)
print(json.dumps(summary))
(out/'frames.json').write_text(json.dumps(log,indent=2,ensure_ascii=False))
(out/'result.json').write_text(json.dumps(summary,indent=2))
n.destroy_node()
rclpy.shutdown()
