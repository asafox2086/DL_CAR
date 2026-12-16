from bottle_localize import *
from pathlib import Path
from rgbd_check import image_data
from collections import deque
assert Path('/sys/class/net/wlan0/address').read_text().strip()=='02:00:00:00:00:03'
out=Path('reports')/('conf_test_'+str(time.time_ns()))
out.mkdir()
print(out,flush=True)
class Study(BottleObserver):
 def detection(self,message):
  d=json.loads(message.data)
  if d.get('status')!='ok':return
  ns=int(d['source_stamp']['sec'])*10**9+d['source_stamp']['nanosec']
  if ns in seen:return
  seen.add(ns)
  b=[i for i in d['detections'] if i['label']=='bottle' and i['confidence']>=.4]
  r=dict(ns=ns,box=b,model=d.get('model'),time_ms=d.get('latency_ms'),roi=d.get('source_roi_xywh'))
  try:
   self.estimate(d)
   if self.result and self.result[-1]['stamp_ns']==ns:r['xyz']=self.result[-1]
  except Exception as e:r['issue']=str(e)
  if len(records)%10==0:
   for m in images:
    if timestamp(m)==ns:
     im=image_data(m,np.uint8,3)
     cv2.imwrite(str(out/(str(ns)+'.jpg')),im if m.encoding=='bgr8' else im[:,:,::-1])
     break
  records.append(r)
  for level,hist in by.items():
   boxes=[i for i in b if i['confidence']>=level]
   if len(boxes)==1 and 'xyz' in r and len(b)==1:
    hist.append(r['xyz'])
    old=self.result
    self.result=hist
    try:result=self.confirmed(require_depth=True,tolerance=.018)
    finally:self.result=old
    if result:r.setdefault('confirmed',{})[str(level)]=result
rclpy.init()
n=rclpy.create_node('group3_threshold_study')
tf=tf2_ros.Buffer()
lis=tf2_ros.TransformListener(tf,n)
seen=set();records=[];images=deque(maxlen=20)
by={k:deque(maxlen=8) for k in (.4,.8,.9,.91,.92,.93,.94,.95,.96,.97,.98,.99)}
o=Study(n,tf,depth_only=True)
sub=n.create_subscription(*TOPICS['rgb'],images.append,qos_profile_sensor_data)
end=time.monotonic()+23
while time.monotonic()<end and len(records)<50:rclpy.spin_once(n,timeout_sec=.08)
(out/'samples.json').write_text(json.dumps(records,ensure_ascii=False))
for k in by:
 print(k,len(records),sum(sum(v['confidence']>=k for v in r['box'])==1 for r in records),sum(str(k) in r.get('confirmed',{}) for r in records))
n.destroy_node()
rclpy.shutdown()
