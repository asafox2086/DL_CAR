"""Fetch and time-align a group 3 mission video. No commands to the drive or arm."""
from datetime import datetime, timezone
from hashlib import sha256
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

HERE=Path(__file__).resolve().parent
REPORT=re.compile(r'mission_\d{8}T\d{12}Z\.json')
MAC='e4:5f:01:cf:19:d6'
SERIAL='usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0'
HOST='ubuntu@192.168.1.109'
OPTS=['-i',str(Path.home()/'.ssh/id_ed25519_tb4_start'),'-o','IdentitiesOnly=yes',
      '-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=6']


def require(ok,reason):
    if not ok:
        raise ValueError(reason)


def ffmpeg_path():
    path=shutil.which('ffmpeg')
    if path:
        return path
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        for root in HERE.parents[:3]:
            for p in (root/'tmp/report_media/imageio_ffmpeg/binaries').glob('ffmpeg-win-x86_64-*.exe'):
                if p.is_file():
                    return str(p)
    raise RuntimeError('请安装 FFmpeg 或 Python 的 imageio-ffmpeg 以导出 MP4')


def check(report_path):
    require(REPORT.fullmatch(report_path.name),'报告文件名不符')
    doc=json.loads(report_path.read_bytes())
    folder=report_path.parent/('video_'+report_path.stem)
    meta=json.loads((folder/'index.json').read_bytes())
    require(doc['schema']==meta['schema']==1 and doc['mode']==meta['mode'] in ('trial','run'),'任务类型不匹配')
    require(doc['status'] in ('finished','stopped','interrupted') and meta['status']!='recording','等待报告与录像写完')
    require((meta['mac'],meta['serial'])==(MAC,SERIAL),'录像设备不符')
    start=datetime.fromisoformat(doc['started_utc'])
    require(start.tzinfo==timezone.utc and start.strftime('mission_%Y%m%dT%H%M%S%fZ.json')==report_path.name
            and meta['mission_file']==report_path.name and meta['mission_started_utc']==doc['started_utc'],'报告起点不符')
    ns=int(start.timestamp())*10**9+start.microsecond*1000
    events=meta['events']
    require(doc['events'][:len(events)]==events and any(v['phase']=='readiness_passed' for v in events),
            '报告与录像的事件不匹配')
    ready=next(v['elapsed_sec'] for v in events if v['phase']=='readiness_passed')
    frames=meta['frames']
    require(0<len(frames)==meta['frame_count']<=2500,'帧计数异常')
    previous=None
    for i,f in enumerate(frames):
        require(f['file']==f'{i:06d}.jpg','帧编号不连续')
        path=folder/f['file']
        stamp=f['stamp_ns']
        require(type(stamp) is int and stamp>=ns+round(ready*1e9) and
                (previous is None or stamp>previous),'源帧时间异常')
        require(not path.is_symlink() and 0<path.stat().st_size==f['bytes']<=8*1024*1024 and
                sha256(path.read_bytes()).hexdigest()==f['sha256'],'原图校验失败 '+f['file'])
        require((f['width'],f['height'])==(frames[0]['width'],frames[0]['height']),'录制期间图像分辨率改变')
        previous=stamp
    require(frames[-1]['stamp_ns']-frames[0]['stamp_ns']<=510*10**9,'录像时间跨度异常')
    require(sum(f['bytes'] for f in frames)==meta['jpeg_bytes']<=240*1024*1024,'数据量不符')
    return folder,doc,meta,ns


def encode(folder,frames,dest):
    # A variable frame-rate mux retains source gaps without invented motion.
    with tempfile.TemporaryDirectory(dir=dest.parent) as work:
        temp=Path(work)/'capture.mp4'
        playlist=Path(work)/'source.ffconcat'
        require(not dest.exists(),'同名视频已存在，请保留原件')
        lines=['ffconcat version 1.0']
        for i,f in enumerate(frames):
            require(f['file']==f'{i:06d}.jpg','无效帧编号')
            rel=os.path.relpath(folder/f['file'],work).replace('\\','/')
            require(re.fullmatch(r"(?:\.\./)*video_mission_[0-9TZ]+/\d{6}\.jpg",rel),'无效视频目录')
            lines.extend(["file '"+rel+"'","option framerate 1000"])
            duration=(frames[i+1]['stamp_ns']-f['stamp_ns'])/1e9 if i+1<len(frames) else .2
            require(math.isfinite(duration) and 0<duration<=510,'帧间隔异常')
            lines.append(f'duration {duration:.9f}')
        playlist.write_text('\n'.join(lines)+'\n',encoding='ascii')
        exe=ffmpeg_path()
        subprocess.run([exe,'-nostdin','-v','error','-xerror','-f','concat','-safe','0','-i',str(playlist),
                        '-an','-c:v','libx264','-crf','18','-preset','fast','-pix_fmt','yuv420p','-fps_mode','vfr',
                        '-video_track_timescale','90000','-movflags','+faststart',str(temp)],check=True,timeout=300)
        subprocess.run([exe,'-nostdin','-v','error','-xerror','-i',str(temp),'-f','null','-'],check=True,timeout=150)
        temp.replace(dest)


def export(path):
    path=path.resolve()
    folder,doc,meta,ns=check(path)
    frames=meta['frames']
    dest=path.with_suffix('.mp4')
    encode(folder,frames,dest)
    with path.with_suffix('.csv').open('w',encoding='utf-8-sig',newline='') as fd:
        writer=csv.writer(fd)
        writer.writerow(['frame','source_ns','video_seconds','mission_seconds','event','source_gap_ms','sha256'])
        events=doc['events']
        for i,f in enumerate(frames):
            t=f['stamp_ns']
            phase=next((x['phase'] for x in reversed(events) if ns+round(x['elapsed_sec']*1e9)<=t),'startup')
            writer.writerow([i,str(t),round((t-frames[0]['stamp_ns'])/1e9,6),round((t-ns)/1e9,6),phase,
                             round((t-frames[i-1]['stamp_ns'])/1e6,3) if i else 0,f['sha256']])
    print('【原始录像】',dest,'帧数',len(frames),'任务状态',doc['status'],'录像状态',meta['status'])
    print('【录像核对】',path.with_suffix('.csv'),'现场投放结果请结合原报告与实际画面核验。')


def fetch(name):
    require(name=='latest' or REPORT.fullmatch(name),'非法报告名称')
    def query(cmd):
        return subprocess.check_output(['ssh','-T',*OPTS,HOST,cmd],timeout=14).decode('utf8').strip()
    if name=='latest':
        name=query('cd ~/tb4_start/reports && ls -1t mission_*.json 2>/dev/null | head -n 1')
    require(REPORT.fullmatch(name),'等待本轮 MissionTrial 或 MissionRun 生成报告')
    folder='video_'+name[:-5]
    root=HERE/'mission_evidence'
    root.mkdir(exist_ok=True)
    final=root/name[:-5]
    if final.is_dir():
        check(final/name)
        return final/name
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        local=Path(tmp)/'bundle'
        local.mkdir()
        subprocess.run(['scp','-q','-r',*OPTS,HOST+':tb4_start/reports/'+name,
                        HOST+':tb4_start/reports/'+folder,str(local)],check=True,timeout=500)
        check(local/name)
        local.rename(final)
    return final/name


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--fetch',metavar='latest|REPORT_NAME')
    mode.add_argument('--local',type=Path)
    args=p.parse_args()
    try:
        export(fetch(args.fetch) if args.fetch else args.local)
    except (OSError,RuntimeError,ValueError,KeyError,TypeError,subprocess.SubprocessError) as exc:
        print('【录像导出】',str(exc),file=sys.stderr)
        sys.exit(2)
