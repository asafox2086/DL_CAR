from bottle_localize import *
from rgbd_check import image_data
from pathlib import Path
import datetime
assert Path('/sys/class/net/wlan0/address').read_text().strip()=='02:00:00:00:00:03'
root=Path('reports')/'E05_table_video'
root.mkdir(exist_ok=False)
rclpy.init()
n=rclpy.create_node('g03_table_video')
tf=tf2_ros.Buffer()
lis=tf2_ros.TransformListener(tf,n)
obs=BottleObserver(n,tf,depth_only=True)
im=deque(maxlen=35)
n.create_subscription(*TOPICS['rgb'],im.append,qos_profile_sensor_data)
stamps=[]
def add(msg):
 d=json.loads(msg.data)
 if d.get('status')!='ok':return
 stamp=d['source_stamp']
 ns=stamp['sec']*1000000000+stamp['nanosec']
 matches=[i for i in im if timestamp(i)==ns]
 if not matches or (stamps and ns<=stamps[-1]['ns']):return
 m=matches[0]
 bgr=image_data(m,np.uint8,3)
 if m.encoding!='bgr8':bgr=bgr[:,:,::-1].copy()
 boxes=[p for p in d['detections'] if p['label']=='bottle' and p['confidence']>=.40]
 rec=dict(ns=ns,bottles=boxes,latency_ms=d.get('latency_ms'),round_trip_ms=d.get('round_trip_ms'),model=d.get('model'),backend=d.get('backend'))
 stamps.append(rec)
 if not cv2.imwrite(str(root/('src%03d.jpg'%len(stamps))), bgr): raise IOError()
n.create_subscription(String,'/atlas/yolo/detections',add,qos_profile_sensor_data)
end=time.monotonic()+21
while time.monotonic()<end:
 rclpy.spin_once(n,timeout_sec=.04)
 if len(stamps)>14 and stamps[-1]['ns']-stamps[0]['ns']>11e9:break
n.destroy_node()
rclpy.shutdown()
(root/'frames.json').write_text(json.dumps(stamps,ensure_ascii=False,indent=2))
print('real frames',len(stamps),'detections',sum(bool(s['bottles']) for s in stamps),flush=True)
assert len(stamps)>3
writer=cv2.VideoWriter(str(root/'bottle_live.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),10,(640,520))
assert writer.isOpened()
try:
 for k,s in enumerate(stamps):
  fr=cv2.imread(str(root/('src%03d.jpg'%(k+1))))
  for b in s['bottles']:
   x,y,u,v=map(int,b['bbox'])
   cv2.rectangle(fr,(x-1,y-1),(u+1,v+1),(20,20,20),1)
   cv2.rectangle(fr,(x,y),(u,v),(255,255,255),1)
   cv2.rectangle(fr,(x-1,y-25),(x+133,y),(255,255,255),-1)
   cv2.putText(fr,'bottle %.3f'%b['confidence'],(x+4,y-7),cv2.FONT_HERSHEY_SIMPLEX,.55,(22,22,22),1,cv2.LINE_AA)
  out=cv2.copyMakeBorder(fr,0,40,0,0,cv2.BORDER_CONSTANT,value=(255,255,255))
  t=datetime.datetime.fromtimestamp(s['ns']/1e9,datetime.timezone(datetime.timedelta(hours=8)))
  label='G03  |  TB4  |  '+t.strftime('%H:%M:%S.%f')[:-3]+'  |  Atlas YOLOv5s  %.1f ms'%s['latency_ms']
  cv2.putText(out,label,(14,506),cv2.FONT_HERSHEY_SIMPLEX,.53,(22,22,22),1,cv2.LINE_AA)
  next_ns=stamps[k+1]['ns'] if k+1<len(stamps) else s['ns']+300000000
  for _ in range(max(1,round((next_ns-stamps[0]['ns'])/1e8)-round((s['ns']-stamps[0]['ns'])/1e8))):writer.write(out)
finally:writer.release()
cap=cv2.VideoCapture(str(root/'bottle_live.mp4'))
print('decoded',cap.read()[0],cap.get(cv2.CAP_PROP_FRAME_COUNT),cap.get(cv2.CAP_PROP_FPS))
cap.release()
