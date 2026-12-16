"""Fetch Group 3's time-matched, unmodified Atlas detection results, then render locally."""
import datetime as dt
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile
import time
from PIL import Image, ImageDraw, ImageFont

BASE=Path(__file__).resolve().parent
OUT=BASE/'AtlasTrial'
SSH=['ssh','-i',str(Path.home()/'.ssh/id_ed25519_tb4_start'),'-o','IdentitiesOnly=yes',
     '-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=6',
     '-o','ServerAliveInterval=6','-o','ServerAliveCountMax=3','ubuntu@192.168.1.109']
CD='grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && cd ~/tb4_start/reports/atlas_trials && '
PAT=r'[0-9]{8}_[0-9]{6}_[0-9]{6}_(?:[0-9]+|sample)'
TZ=dt.timezone(dt.timedelta(hours=8))

def listing():
    res=subprocess.check_output(SSH+[CD+"find . -mindepth 1 -maxdepth 2 -printf '%P\\n'"],
                                timeout=18,text=True).splitlines()
    names=sorted(n for n in res if re.fullmatch(PAT,n) and not n.endswith('_sample'))
    return [(n,n+'/complete.json' in res) for n in names]

def fetch(name):
    if not re.fullmatch(PAT,name):raise ValueError('invalid take')
    dest=OUT/name
    dest.mkdir(parents=True,exist_ok=True)
    if (dest/'download.ok').is_file():return dest
    cmd=CD+f'cd {name} && test -f complete.json && tar -cf - complete.json frames.csv detections.jsonl rgb'
    with subprocess.Popen(SSH+[cmd],stdout=subprocess.PIPE) as proc:
        with tarfile.open(fileobj=proc.stdout,mode='r|') as tf:
            for m in tf:
                if m.isdir() and m.name.rstrip('/')=='rgb':continue
                if not m.isfile() or not re.fullmatch(r'complete\.json|frames\.csv|detections\.jsonl|rgb/\d{6,9}\.jpg',m.name):
                    raise ValueError('unexpected entry')
                path=dest/m.name
                path.parent.mkdir(exist_ok=True)
                if not path.resolve().is_relative_to(dest.resolve()):raise ValueError('unexpected target')
                with tf.extractfile(m) as src, path.open('wb') as dst:shutil.copyfileobj(src,dst)
        if proc.wait():raise RuntimeError('copy interrupted')
    meta=json.loads((dest/'complete.json').read_bytes())
    if len(list((dest/'rgb').glob('*.jpg')))!=meta['matched']:raise ValueError('image count mismatch')
    (dest/'download.ok').touch()
    return dest

def render(folder):
    movie=folder/'Atlas.mp4'
    if movie.exists():return movie
    ff=shutil.which('ffmpeg') or next((BASE.parents[1]/'tmp/report_media/imageio_ffmpeg/binaries').glob('ffmpeg*.exe'),None)
    if not ff:
        import imageio_ffmpeg
        ff=imageio_ffmpeg.get_ffmpeg_exe()
    events=[json.loads(row) for row in (folder/'detections.jsonl').read_text(encoding='utf8').splitlines()]
    if len(events)!=json.loads((folder/'complete.json').read_bytes())['events']:raise ValueError('event count mismatch')
    if not events:raise ValueError('没有收到识别结果，请检查 Atlas 识别桥')
    def font(size):
        try:return ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',size)
        except OSError:return ImageFont.load_default(size=size)
    heading,body=font(16),font(14)
    tmp=folder/'Atlas.partial.mp4'
    args=[str(ff),'-v','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','640x536','-r','10',
          '-i','pipe:0','-an','-c:v','libx264','-threads','2','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(tmp)]
    stamps=[(e['source_ns'] or e['received_ns']) for e in events]
    frames=0
    with subprocess.Popen(args,stdin=subprocess.PIPE) as proc:
        for i,e in enumerate(events):
            data=e['atlas']
            frame=Image.new('RGB',(640,536),(20,25,32))
            draw=ImageDraw.Draw(frame)
            if e['image']:
                if e['image']!=f"rgb/{e['seq']:06}.jpg":raise ValueError('frame id mismatch')
                with Image.open(folder/e['image']) as raw:
                    if raw.size!=(640,480):raise ValueError('unexpected camera resolution')
                    frame.paste(raw,(0,0))
                for item in data['detections']:
                    x,y,u,v=map(int,item['bbox'])
                    color='#5dfac5' if item['label']=='bottle' else '#ffd470'
                    text=f"{item['label']}  {item['confidence']:.3f}"
                    draw.rectangle((x,y,u,v),outline=color,width=3)
                    top=max(0,y-23)
                    w=draw.textlength(text,font=heading)+14
                    left=min(x,640-w)
                    draw.rectangle((left,top,left+w,top+21),fill=color)
                    draw.text((left+6,top+1),text,font=heading,fill='#101820')
            else:
                draw.text((320,230),'ATLAS OFFLINE' if data['status']!='ok' else 'NO MATCHING RGB FRAME',
                          anchor='mm',font=heading,fill='white')
            when=dt.datetime.fromtimestamp(stamps[i]/1e9,TZ).strftime('%Y-%m-%d   %H:%M:%S.%f')[:-3]
            draw.text((12,486),f"G03    /    Atlas     {data.get('model','')}     {data.get('backend','')}",font=heading,fill='white')
            draw.text((627,486),when,anchor='ra',font=heading,fill='white')
            draw.text((12,511),f"#{e['seq']:04}      Targets  {len(data['detections'])}       Inference  {data.get('latency_ms','-')} ms       Round trip  {data.get('round_trip_ms','-')} ms",
                      font=body,fill='#c1d0db')
            if i==len(events)//2:frame.save(folder/'preview.png')
            end=stamps[i+1] if i+1<len(events) else stamps[i]+300000000
            copies=max(1,round((end-stamps[0])/1e8)-frames)
            if copies>1200:raise ValueError('excessive timestamp gap')
            buf=frame.tobytes()
            for _ in range(copies):proc.stdin.write(buf)
            frames+=copies
        proc.stdin.close()
        if proc.wait():raise RuntimeError('video encode failed')
    subprocess.run([str(ff),'-v','error','-xerror','-i',str(tmp),'-f','null','-'],check=True)
    tmp.replace(movie)
    return movie

if __name__=='__main__':
    name=sys.argv[1] if len(sys.argv)>1 else 'latest'
    if name=='latest' or name=='--since':
        after=sys.argv[2] if name=='--since' else ''
        for _ in range(4):
            found=[pair for pair in listing() if pair[0]>after]
            if found and found[-1][1]:
                name=found[-1][0]
                break
            time.sleep(1)
        else:sys.exit('还没有已结束的示教录像。请在示教退出后再导出。')
    print(render(fetch(name)))
