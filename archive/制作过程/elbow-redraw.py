from pathlib import Path
import subprocess,sys
sys.stdout.reconfigure(encoding="utf-8")
sys.path.insert(0,'tmp/report_media')
import imageio_ffmpeg as ff
exe=ff.get_ffmpeg_exe()
base=Path('小车实验证据/109_20261212')

from zipfile import ZipFile
from datetime import datetime,timedelta,timezone
from PIL import Image,ImageDraw,ImageFont
import json,csv,math,functools
folder=base/'joint_check_01'
tmp=Path('tmp/report_media/arm3')
tmp.mkdir(parents=True,exist_ok=True)
out=Path('DL_CAR/media/videos/elbow.mp4')
z=ZipFile(folder/'arm_home_a_3clips.zip')
assert z.testzip()==None
names=['home_a01','home_a02b','home_a03']
clips=[]
for idx,n in enumerate(names):
    t=json.loads(z.read(n+'/trace.json'))
    times=json.loads(z.read(n+'/frames.json'))
    s=t['samples']
    t['requested']=next(r['goal'][2] for r in t['all_axes'] if r['goal'][2]!=t['all_axes'][0]['goal'][2])
    assert all(x['errors']==[0]*5 and x['enabled']==[1]*5 for x in t['all_axes'])
    assert len(s)==len(t['all_axes'])
    assert (s[0][1],s[-1][1])==[(2297,2288),(2288,2283),(2283,2280)][idx]
    clips.append((n,t,times))
tz=timezone(timedelta(hours=8))
def clock(t):
    return datetime.fromtimestamp(t,tz).strftime('%H:%M:%S.%f')[:-3]
with (tmp/'sample-check.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f)
 w.writerow(['片段','北京时间（近似）','段内采样时刻 s','13号实测刻度','13号目标寄存器','原始电流刻度','五轴最低电压 V','其余关节最大变化刻度','本段点动目标','源文件'])
 for j,(n,t,frames) in enumerate(clips):
    for (sec,pos,cur,v,drift),row in zip(t['samples'],t['all_axes']):
        assert row['ticks'][2]==pos
        w.writerow([j+1,clock(t['time_origin']+sec),sec,pos,row['goal'][2],cur,v,drift,t['requested'],n+'.json'])
W,H=1600,900
ink='#181818';muted='#5a5a5a';teal='#262626';orange='#808080';grid='#dedede';bg='#ffffff'
@functools.lru_cache(None)
def font(size,bold):
    return ImageFont.truetype('C:/Windows/Fonts/'+('msyhbd.ttc' if bold else 'msyh.ttc'),size)
def txt(p,x,y,s,size=24,col=ink,b=False,an='lm'):
    p.text((x,y),str(s),font=font(size,b),anchor=an,fill=col)
def graph(p,i,x0,y0,x1,y1,rel=None,labels=True):
    t=clips[i][1];s=t['samples'];z0=s[0][0];span=s[-1][0]-z0
    xx=lambda t: x0+(x1-x0)*(t-z0)/span
    yy=lambda v: y1-(y1-y0)*(v-2274)/26
    for y in [2300,2290,2280]:
        p.line((x0,yy(y),x1,yy(y)),fill=grid,width=2)
        if labels:txt(p,x0-11,yy(y),y,19,muted,False,'rm')
    for x in range(x0,x1,15):
        p.line((x,yy(t['requested']),min(x+8,x1),yy(t['requested'])),fill=orange,width=2)
    vals=[(xx(r[0]),yy(r[1])) for r in s if rel is None or r[0]<=rel+.00001]
    if vals:
        if len(vals)>1:p.line(vals,fill=teal,width=2,joint='curve')
        for x,y in vals:p.ellipse((x-1,y-1,x+1,y+1),fill=teal)
        x,y=vals[-1]
        p.ellipse((x-7,y-7,x+7,y+7),fill=teal,outline='#ffffff',width=2)
    txt(p,x0,y1+18,'0 s',18,muted)
    txt(p,x1,y1+18,'%.2f s'%span,18,muted,False,'rm')
def sheet():
    img=Image.new('RGB',(W,H),bg);p=ImageDraw.Draw(img)
    txt(p,55,54,'第 3 组     /     E03     /     2026.12.12',22,teal,True)
    txt(p,55,123,'三段点动后，肘关节位置从 2297 变为 2280',45,ink,True)
    txt(p,55,185,'13 号舵机的净变化为 17 刻度（约 1.49°）。其余四轴在各段内的最大偏移为 1 刻度。',27,muted)
    for i,(name,t,frames) in enumerate(clips):
        x=52+i*505
        p.rounded_rectangle((x,240,x+483,655),18,fill='white')
        txt(p,x+26,285,'第 '+str(i+1)+' 段',26,ink,True)
        txt(p,x+449,285,clock(t['time_origin']+t['samples'][0][0])[:5],24,muted,False,'rm')
        graph(p,i,x+86,335,x+450,495)
        s=t['samples']
        txt(p,x+24,560,'点动目标  '+str(t['requested'])+'      段末  '+str(s[-1][1]),24,ink,True)
        txt(p,x+24,608,'电流绝对值峰值  '+str(max(abs(r[2]) for r in s))+' 刻度',22,muted)
    txt(p,55,702,'实线为编码器实测值，虚线为该段点动目标。横轴从每段首次采样开始计时。',23,muted)
    txt(p,55,772,'第三段点动目标 2276，实测 2278。转入保持后目标为 2279，实测 2280。',29,ink,True)
    txt(p,55,835,'原复查把两个阶段的读数相减，得到 4 刻度并触发暂停。分段核对后，误差分别为 2 和 1 刻度。',25,teal)
    return img
summary=sheet()
summary.save(tmp/'summary.png')
fps=12
raw=tmp/'real.mjpeg'
layout=tmp/'layout.mkv'
count=0
anim= subprocess.Popen([exe,'-loglevel','error','-y','-f','rawvideo','-pixel_format','rgb24','-video_size','1600x900','-framerate',str(fps),'-i','pipe:0','-c:v','libx264rgb','-preset','ultrafast','-crf','0',str(layout)],stdin=subprocess.PIPE)
with raw.open('wb') as f:
 for i,(name,t,frames) in enumerate(clips):
    s=t['samples']
    t0=s[0][0];t1=s[-1][0]
    nf=round((t1-t0)*fps)+1
    for j in range(nf):
        rel=min(t1,t0+j/fps)
        frame=min(frames,key=lambda r:abs(r[1]-t['time_origin']-rel))
        seq=min(range(len(s)),key=lambda k:abs(s[k][0]-rel))
        a=s[seq]
        assert abs(frame[1]-t['time_origin']-rel)<.16
        f.write(z.read(name+'/%04d.jpg'%frame[2]))
        img=Image.new('RGB',(W,H),bg);p=ImageDraw.Draw(img)
        txt(p,48,53,'肘关节分段点动',40,ink,True)
        txt(p,428,55,'13 号舵机     /     空爪     /     底盘静止',24,muted)
        txt(p,1536,53,'第 3 组      E03        %02d   /   03'%(i+1),26,teal,True,'rm')
        txt(p,48,111,'车载相机   ·   原速',21,muted)
        txt(p,688,111,clock(frame[1])+'  北京时间',20,muted,False,'rm')
        txt(p,720,111,'夹爪边缘   ·   固定区域放大 8 倍',21,muted)
        txt(p,1536,111,'灰色虚线为固定参照',20,muted,False,'rm')
        txt(p,49,665,'13 号实测刻度',22,muted)
        txt(p,49,726,a[1],52,teal,True)
        txt(p,315,665,'本段点动目标',22,muted)
        txt(p,315,726,t['requested'],45,orange,True)
        txt(p,49,793,'电流原始值   %d     /     最低电压   %.1f V'%(a[2],a[3]),23,ink)
        txt(p,49,856,'以图像时间匹配最近采样，片段间等待已剪去。',20,muted)
        txt(p,735,661,'位置随时间变化   /   刻度',21,muted)
        txt(p,1536,661,'实线为实测值，虚线为点动目标',20,muted,False,'rm')
        graph(p,i,798,704,1534,840,a[0])
        anim.stdin.write(img.tobytes())
        count+=1
 for n in range(fps*6):
    anim.stdin.write(summary.tobytes())
    count+=1
anim.stdin.close()
assert anim.wait()==0
print('video frames, total',count,'segments',count-6*fps)
lim=count-6*fps-1
filtergraph=("[1:v]split=2[full][area];[area]crop=102:60:92:250,scale=816:480:flags=bicubic[mag];"
             "[0:v][full]overlay=48:142:eof_action=pass:repeatlast=0[panel];"
             "[panel][mag]overlay=720:142:eof_action=pass:repeatlast=0[b];"
             "[b]drawbox=x=138:y=388:w=108:h=66:color=white:t=1:enable='lte(n,%d)'[c];"%lim)
for sy in range(144,612,24):
    filtergraph+="[c]drawbox=x=1320:y=%d:w=2:h=12:color=0xaaaaaa:t=fill:enable='lte(n,%d)'[c];"%(sy,lim)
filtergraph+="[c]format=yuv420p[out]"
subprocess.run([exe,'-loglevel','error','-y','-i',str(layout),'-framerate',str(fps),'-f','mjpeg','-i',str(raw),'-filter_complex',filtergraph,'-map','[out]','-an','-c:v','libx264','-preset','fast','-crf','16','-movflags','+faststart',str(out)],check=True)
for ts in [0.6,10,15,20]:
    subprocess.run([exe,'-loglevel','error','-y','-ss',str(ts),'-i',str(out),'-frames:v','1','-vf','scale=1000:-2',str(tmp/('review'+str(ts)+'.png'))],check=True)
print(out,out.stat().st_size)


