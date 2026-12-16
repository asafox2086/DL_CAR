import argparse,subprocess,sys,json,time,threading
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--host',required=True);p.add_argument('--user',default='ubuntu');p.add_argument('--key',default=str(Path.home()/'.ssh/id_ed25519_tb4_start'));p.add_argument('--arm-stowed',action='store_true');a=p.parse_args()
if not a.arm_stowed:p.error('先收拢机械臂、清空线缆和周围空间，再加 --arm-stowed')
if not Path(a.key).is_file():raise SystemExit('找不到本机私钥。先按手册完成免密SSH，不使用他人的密钥。')
closed=threading.Event();ready=[None];lock=threading.Lock()
ssh=['ssh','-T','-i',a.key,'-o','BatchMode=yes','-o','IdentitiesOnly=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=6',a.user+'@'+a.host,'bash ~/tb4_start/run.sh keyboard']
proc=subprocess.Popen(ssh,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,encoding='utf-8',errors='replace',bufsize=1)
def send(**items):
 if ready[0] is None or proc.poll() is not None:return
 items['elapsed']=time.monotonic()-ready[0]
 with lock:proc.stdin.write(json.dumps(items)+'\n');proc.stdin.flush()
def keys():
 import msvcrt
 while msvcrt.kbhit():msvcrt.getwch()
 next_ping=0
 while not closed.wait(.025):
  if time.monotonic()>next_ping:send(kind='heartbeat');next_ping=time.monotonic()+.2
  while msvcrt.kbhit():
   k=msvcrt.getwch().lower()
   if k=='\x03':k='q'
   if k in 'wasd q':send(key=k)
   if k=='q':return
try:
 for line in proc.stdout:
  try:msg=json.loads(line)
  except ValueError:print(line,end='',flush=True);continue
  print(msg.get('text',''),json.dumps({k:v for k,v in msg.items() if k not in ['text','kind']},ensure_ascii=False),flush=True)
  if msg.get('kind')=='ready':ready[0]=time.monotonic();threading.Thread(target=keys,daemon=True).start()
 code=proc.wait()
except KeyboardInterrupt:
 try:send(key='q')
 except OSError:pass
 code=130
except OSError as e:
 print('【停止】连接或本机工具异常：'+str(e),flush=True);code=2
finally:
 closed.set()
 if proc.poll() is None:
  send(key='q')
  try:proc.wait(timeout=5)
  except subprocess.TimeoutExpired:proc.terminate()
raise SystemExit(code)
