from pathlib import Path
from dynamixel_sdk import PortHandler,PacketHandler,GroupSyncRead
import datetime, time, fcntl, json, subprocess, statistics
print(datetime.datetime.now(datetime.timezone.utc).isoformat(),flush=True)
cfg=json.loads(Path('arm_config.json').read_text())
assert Path('/sys/class/net/wlan0/address').read_text().strip()==cfg['mac']=='02:00:00:00:00:03'
dev=Path('/dev/serial/by-id')/cfg['serial']
assert dev.name=='usb-FTDI_FT232R_USB_UART_GROUP003-if00-port0'
print('identity confirmed',dev.name,'USB present',dev.exists(),flush=True)
if not dev.exists(): raise SystemExit(2)
ids=range(11,16)
with Path('keyboard.lock').open('a') as lock:
 fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 if subprocess.run(['fuser',str(dev)],capture_output=True).returncode!=1:raise RuntimeError('busy')
 p=PortHandler(str(dev))
 h=PacketHandler(2.0)
 if not p.setBaudRate(1000000): raise RuntimeError('no port')
 try:
  fcntl.flock(p.ser.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
  g=GroupSyncRead(p,h,64,83)
  ok=set()
  for t in range(2):
   for i in ids:
    if i in ok:continue
    status=h.ping(p,i)
    if status==(1020,0,0):ok.add(i)
    else:print('ping',t,i,status,flush=True)
   if len(ok)==5:break
   time.sleep(.3)
  print('online',sorted(ok),flush=True)
  if not ok:raise SystemExit(2)
  for i in sorted(ok):g.addParam(i)
  data=[]
  for t in range(50):
   rc=g.txRxPacket()
   if rc: print('read_failure',rc);break
   row={}
   for i in sorted(ok):
    if not g.isAvailable(i,64,83):raise RuntimeError('missing '+str(i))
    get=lambda q,n:g.getData(i,q,n)
    cur=get(126,2)
    pos=get(132,4)
    row[i]=dict(V=get(144,2)/10,torque=get(64,1),err=get(70,1),temp=get(146,1),pos=pos if pos<2**31 else pos-2**32,cur=cur if cur<32768 else cur-65536)
   data.append(row)
   time.sleep(.105)
  if data:
   vm=[min(m['V'] for m in f.values()) for f in data]
   print('n',len(vm),'under10.8',sum(v<10.8 for v in vm),'under11',sum(v<11 for v in vm),'min',min(vm),'max',max(m['V'] for f in data for m in f.values()))
   for i in sorted(ok):
    vv=[f[i]['V'] for f in data]
    print(i,'V min/median/max',min(vv),statistics.median(vv),max(vv),'torque',sorted(set(f[i]['torque'] for f in data)),'err',sorted(set(f[i]['err'] for f in data)),'last',data[-1][i])
 finally:
  p.closePort()
