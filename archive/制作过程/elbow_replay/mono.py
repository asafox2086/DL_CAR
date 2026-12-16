from pathlib import Path
import sys,json,math,subprocess,datetime,os,bisect
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import matplotlib as mpl
mpl.use("Agg")
from style import setup_style,polish_axes,METHOD_COLORS
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
tmp=Path('tmp/elbow_replay')
src=Path('小车实验证据/109_20261212/joint_check_01')
out=Path('DL_CAR/media/videos/elbow-trace')
f=src/'arm_trace_20261212T090700729827Z.json'
a=json.loads(f.read_bytes())['samples']
t=np.array([v['t'] for v in a])
pos=np.array([v['ticks'][2] for v in a])
y=(pos[0]-pos)*360/4096
assert len(t)==253 and t.shape==y.shape and (np.diff(t)>0).all() and np.isfinite(y).all() and y.max().round(2)==16.26 and round(y[-1],2)==15.91
k=y.argmax()
blue=red=ink=teal='#212121'; pale='#dddddd'; grey='#666666'
ms='C:/Windows/Fonts/msyh.ttc'
bold='C:/Windows/Fonts/msyhbd.ttc'
def ft(size=16,b=False):return FontProperties(fname=bold if b else ms,size=size)
tz=datetime.timezone(datetime.timedelta(hours=8))
def ts(t):return datetime.datetime.fromtimestamp(t,tz).strftime('%H:%M:%S.%f')[:12]
pre=ts(json.loads((src/'lift_1705/streams.json').read_bytes())['rgb']['stamp_ns']/1e9)
post=ts(next(v[1] for v in json.loads((src/'E03-wide/frames.json').read_bytes()) if v[2]==2))
print(pre,post,t[k],t[-1])
exe=str(next(Path('tmp/report_media/imageio_ffmpeg/binaries').glob('ffmpeg*.exe')))
fps=20; W=1600;H=960
cmd=[exe,'-hide_banner','-loglevel','error','-y','-f','rawvideo','-pixel_format','rgb24','-video_size','1600x960','-framerate',str(fps),'-i','-','-i',str(src/'lift_1705/rgb.jpg'),'-i',str(src/'E03-wide/0002.jpg'),'-filter_complex','[1:v]scale=520:390:flags=lanczos[a];[2:v]scale=520:390:flags=lanczos[b];[0:v][a]overlay=50:150[r];[r][b]overlay=594:150,format=yuv420p[v]','-map','[v]','-an','-c:v','libx264','-preset','veryfast','-threads','4','-crf','16','-movflags','+faststart',str(out.with_suffix('.mp4'))]
img=Image.new('RGB',(W,H),'white');d=ImageDraw.Draw(img)
from functools import lru_cache
@lru_cache(32)
def pf(size,b):return ImageFont.truetype(bold if b else ms,size)
def txt(x,y,s,n,col=ink,b=False,anchor='lm'):d.text((x,y),s,font=pf(n,b),fill=col,anchor=anchor)
txt(50,51,'13 号肘关节连续键控',39,ink,True)
txt(1550,54,'第 3 组     2026 年 12 月 12 日     253 帧实测反馈',23,grey,False,'rm')
d.line((50,94,1550,94),pale,2)
txt(50,122,'键控前    '+pre,22,grey)
txt(594,122,'键控后    '+post,22,grey)
txt(1114,122,'实车静帧对照',21,teal,True,'rm')
d.rectangle([1140,150,1550,540],fill='#f8f8f8')
txt(1172,195,'13 号编码器反馈',25,ink,True)
txt(1172,368,'最大偏转',24,grey);txt(1515,368,'16.26°',31,red,True,'rm')
txt(1172,423,'稳定偏转',24,grey);txt(1515,423,'15.91°',31,teal,True,'rm')
txt(1172,494,'保持目标 2096     实测 2100',22,ink)
txt(50,592,'相对起点的偏转角（°）',26,ink,True)
txt(1550,592,'实测反馈回放     1 倍速',22,grey,False,'rm')
X=lambda v:round(98+1440*v/23)
Y=lambda v:round(856-v*11.8)
for v in range(0,20,5):
 d.line((98,Y(v),1538,Y(v)),pale,2);txt(78,Y(v),str(v),21,grey,False,'rm')
for v in range(0,23,2):
 txt(X(v),882,str(v),21,grey,False,'mm')
txt(1538,924,'记录时间（秒）',20,grey,False,'rm')
txt(50,924,'起点 2281 刻度     每圈 4096 刻度     五轴电压 12.0～12.4 V',21,grey)
pts=[(X(u),Y(v)) for u,v in zip(t,y)]
d.line(pts,'#cdcdcd',2)
master=img
with subprocess.Popen(cmd,stdin=subprocess.PIPE,creationflags=0x08000000) as p:
 for frame in range(math.ceil(t[-1]*fps)+1):
  sec=min(t[-1],frame/fps);i=max(0,bisect.bisect_right(t,sec)-1)
  img=master.copy();d=ImageDraw.Draw(img)
  txt(1172,263,f'{y[i]:.2f}°',56,teal,True)
  txt(1172,322,f'{pos[i]} 刻度     {t[i]:.2f} 秒',22,grey)
  x1,y1=pts[i]
  if i>0:d.line(pts[:i+1],blue,2)
  if i>=k:
   px,py=pts[k]
   d.ellipse((px-7,py-7,px+7,py+7),red)
   txt(px,638,'16.26°',24,red,True,'mm')
  d.line((x1,y1,x1,856),teal,1);d.ellipse((x1-8,y1-8,x1+8,y1+8),teal)
  p.stdin.write(img.tobytes())
 p.stdin.close()
 assert p.wait()==0
subprocess.run([exe,'-loglevel','error','-y','-ss','9','-i',str(out.with_suffix('.mp4')),'-frames:v','1',str(tmp/'mono.jpg')],check=True,creationflags=0x08000000)

