from pathlib import Path
import os,json,cv2,hashlib,urllib.request,time
from atlas_bridge import NoRedirect
assert Path('/sys/class/net/wlan0/address').read_text().strip()=='02:00:00:00:00:03'
folder=Path(os.environ.get('CAPTURE_ROOT','reports'))
opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect())
headers={'Authorization':'Bearer '+Path(os.environ['ATLAS_TOKEN_FILE']).read_text().strip(),'Content-Type':'image/jpeg'}
rows=[]
for group in ['ground_capture_1212','E05_table_run1','E05_table_run2','conf_test_1797299155298790061','conf_test_1797299228122443272']:
 for f in sorted((folder/group).glob('*.jpg')):
  img=cv2.imread(str(f))
  assert img.shape==(480,640,3)
  ok,jpg=cv2.imencode('.jpg',img[96:,128:512],[cv2.IMWRITE_JPEG_QUALITY,92])
  assert ok
  request=urllib.request.Request('http://127.0.0.1:8765/detect',jpg.tobytes(),headers,method='POST')
  with opener.open(request,timeout=4) as r: result=json.load(r)
  boxes=[x for x in result['detections'] if x['label']=='bottle']
  rows.append(dict(file=f.relative_to(folder).as_posix(),sha256=hashlib.sha256(f.read_bytes()).hexdigest(),model=result.get('model'),backend=result.get('backend'),bottles=boxes))
  time.sleep(.22)
print(json.dumps(rows))
