import json,csv,shutil,statistics,hashlib
from pathlib import Path
from PIL import Image
from reportlab.pdfgen import canvas
root=Path('DL_CAR'); report=root/'report'; data=root/'data';photos=root/'media/photos';raw=Path('小车实验证据');e=raw/'109_20261212';j=e/'joint_check_01';d=raw/'109_20261215';aut=next(Path('output').rglob('自动抓取实测')); vis=data/'recognition';arm=data/'robot'
def load(f):return json.loads(f.read_text(encoding='utf-8-sig'))
def put(path,d):
 path.parent.mkdir(exist_ok=True,parents=True);path.write_text(json.dumps(d,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
def copy(f,out):
 out.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(f,out)
for f,n in [(e/'atlas-direct-photo.txt','photo-response.txt'),(e/'atlas-direct-live.txt','live-10.txt'),(e/'atlas-check.txt','cpu-10.txt'),(e/'bottle_1212_a/rgb.jpg','photo.jpg'),(j/'E05_table_video/frames.json','live-45.json'),(e/'near_1212/streams.json','camera.json')]:copy(f,vis/n)
copy(j/'E05_table_video/bottle_live.mp4',root/'media/videos/bottle-live.mp4')
copy(aut/'高位持瓶.jpg',photos/'held.jpg');copy(aut.parent.parent/'下探终点实测_20261215_141529.jpg',photos/'low.jpg')
copy(aut/'抓取记录.txt',arm/'lift.txt')
copy(j/'E03-桌面点动.csv',arm/'wrist-jaw.csv')
copy(d/'grip_sweep.json',arm/'simulation.json')
for src,name in [(e/'survey-preflight.txt','plan-a.txt'),(j/'E06-explore-check.txt','plan-b.txt'),(d/'map_check-094527.txt','map-stream.txt')]:copy(src,data/'maps'/name)
for f in sorted(raw.rglob('map.pgm')):
 n={'20261212_102231':'before','20261212_102501':'after'}.get(f.parent.name,f.parent.name)
 for ext in ['.yaml','.pgm']:copy(f.with_suffix(ext),data/'maps'/n/('map'+ext))
 im=Image.open(f)
 if n in ['20261212_102359','20261215_094718']:im.save(photos/(n+'.png'))
for name in ['E05_probe_A','E05_probe_B','E05_supported','E05_table_run1','E05_table_run2','E05_table_run3']:
 for f in ['frames.json','result.json']:copy(j/name/f,vis/name/f)
 for f in (j/name).glob('*.jpg'):copy(f,vis/name/f.name)
for i,f in enumerate(sorted(d.glob('conf*/samples.json'))):
 copy(f,vis/f.parent.name/f.name)
 for img in f.parent.glob('*.jpg'):copy(img,vis/f.parent.name/img.name)
for file in (e/'ground_capture_1212').glob('*.jpg'):copy(file,vis/'ground_capture_1212'/file.name)
cross=load(d/'cross_scene-095348.txt');put(vis/'cross-scene.json',cross)
for item in cross:assert hashlib.sha256((vis/item['file']).read_bytes()).hexdigest()==item['sha256']
def named(f,keys):return {k:v for k,v in load(f).items() if k in keys}
put(arm/'calibration.json',named(e/'arm_config.json',['home','tests']))
put(arm/'readback.json',named(e/'arm-readonly-5rounds.json',['time','rounds']))
put(arm/'teaching.json',named(aut.parent/'bottle_pick_profile.json',['jaw_open','jaw_closed','target','poses','sealed']))
put(arm/'packages.json',named(d/'check-102040.json',['utc','manifest_count','mismatch']))
put(arm/'ros-health.json',[{'item':i['item'],'status':i['ok'],'details':i['details']} for i in load(e/'20261212_015935.json') if any(k in i['item'] for k in ['数据','时钟','TF ','图像','软件包','网页','turtlebot4.service'])])
put(vis/'pairing.json',[dict(file=f.name,**json.loads(l[l.index('{'):])) for f in sorted(j.glob('E06-RGBD*.txt')) for l in f.read_text(encoding='utf8').splitlines() if 'pair_difference_ms' in l])
for f in ['E06-static-table-3','E06-static-table-3b','E06-static-bottle']:
 (vis/(f+'.txt')).write_text('depth '+(j/(f+'.txt')).read_text(encoding='utf-8-sig').split('depth ')[-1],encoding='utf8')
for f in vis.glob('E05*/frames.json'):
 a=load(f);print(f.parent.name,len(a))
a=load(vis/'live-45.json');print(len(a),sum(bool(r['bottles']) for r in a),[statistics.median(i[k] for i in a) for k in ['latency_ms','round_trip_ms']])
print(str(load(arm/'simulation.json'))[:320]);print(str(load(arm/'ros-health.json'))[:600])
