"""Read-only angular measurements for the group 3 route recorder.

Uses measured encoder ticks, never the commanded position, path length or jaw.
The live display is sampled. Use the complete trace for settled displacement.
"""
from pathlib import Path
import hashlib
import json
import math
import re
import statistics
import subprocess

SERIAL = 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0'
MAC = 'e4:5f:01:cf:19:d6'
TAG = re.compile(r'arm_trace_[0-9]{8}T[0-9]{12}Z\.json')
AXES = (11, 12, 13, 14)


def degrees(delta):
    return delta * 360.0 / 4096


def sweep(rows):
    """From the median of the first five samples, measure the largest
    displacement to another stationary window, including before a return.
    """
    if len(rows) < 10:
        raise ValueError('稳定采样不足')
    history = []
    previous = None
    for r in rows:
        t, pos = r['t'], r['ticks']
        if not math.isfinite(t) or (previous is not None and not 0 < t-previous <= .5):
            raise ValueError('时间戳不连续')
        previous = t
        if len(pos)!=5 or any(type(p) is not int or not 0 <= p <= 4095 for p in pos[:4]):
            raise ValueError('关节读数越界')
        if r['enabled'] != [1]*5 or r['errors'] != [0]*5:
            raise ValueError('舵机状态异常')
        if len(r['voltage'])!=5 or any(not 11 <= v <= 13.5 for v in r['voltage']):
            raise ValueError('电压需复核')
        if history and any(abs(x-y)>44 for x,y in zip(pos[:4],history[-1])):
            raise ValueError('读数跳变')
        history.append(pos[:4])

    result = []
    for col, joint in enumerate(AXES):
        values = [p[col] for p in history]
        def stable(i):
            w = values[i-4:i+1]
            return statistics.median(w) if max(w)-min(w) <= 2 else None
        origin = stable(4)
        if origin is None:
            raise ValueError('起始位不稳定')
        candidates = [(i,stable(i)) for i in range(9,len(values))]
        candidates = [(i,p) for i,p in candidates if p is not None]
        if not candidates:
            raise ValueError('缺少后续稳定采样')
        idx,peak = max(candidates,key=lambda pair:abs(pair[1]-origin))
        delta = peak-origin
        result.append(dict(axis=joint,start=origin,settled=peak,
                           sample_index=idx,delta_ticks=delta,
                           degrees=round(degrees(delta),4),
                           at_least_15=abs(delta)*360>=15*4096,
                           at_least_30=abs(delta)*360>=30*4096))
    return result


def evaluate(doc):
    if (doc['schema'],doc['mac'],doc['serial']) != (1,MAC,SERIAL):
        raise ValueError('采样来源不符')
    if doc['operating_modes']!={str(i):3 if i<15 else 5 for i in range(11,16)}:
        raise ValueError('模式不符')
    if set(doc['summary']['review'])-{'outside_recorded_home','stationary','snapshot'}:
        raise ValueError('采样存在待复核项目')
    if doc['summary']['count']!=len(doc['samples']):
        raise ValueError('采样数不符')
    return sweep(doc['samples'])


def fetch(name):
    if not TAG.fullmatch(name):
        raise ValueError('记录名称无效')
    args=['ssh','-T','-i',str(Path.home()/'.ssh/id_ed25519_tb4_start'),
          '-o','IdentitiesOnly=yes','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
          '-o','ConnectTimeout=6','ubuntu@192.168.1.109',
          'cat ~/tb4_start/reports/'+name]
    return subprocess.run(args,stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                          timeout=20,check=True).stdout


class AngleDisplay:
    def __init__(self):
        self.start = {}
        self.trace = None

    def observe(self, line):
        try:
            head,sep,fields=line.partition('{')
            if not sep or not head.startswith(('【起点】','【连续移动】','【路径观测】')):
                return
            item=json.loads('{'+fields)
            if head.startswith('【起点】'):
                self.start={v['id']:int(v['actual']) for v in item['axes'] if v['id'] in AXES}
            elif head.startswith('【路径观测】'):
                if TAG.fullmatch(item['file']):
                    self.trace=item['file']
            elif item['id'] in self.start:
                joint=item['id']
                ticks=int(item['position'])-self.start[joint]
                print(f'【实测角度】{joint} 号相对本段起点 {degrees(ticks):+.2f}°（采样值）',flush=True)
        except (KeyError,TypeError,ValueError,OverflowError,OSError):
            return

    def finish(self):
        if not self.trace:
            return
        try:
            raw=fetch(self.trace)
            result=evaluate(json.loads(raw))
            folder=Path(__file__).resolve().parent/'arm_observations'
            folder.mkdir(exist_ok=True)
            path=folder/self.trace
            if path.exists() and path.read_bytes()!=raw:
                raise ValueError('同名记录不同，保留原件')
            if not path.exists():
                with path.open('xb') as f:
                    f.write(raw)
            summary=dict(source=self.trace,sha256=hashlib.sha256(raw).hexdigest(),
                         metric='max absolute settled displacement since start',axes=result)
            path.with_suffix('.angles.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf8')
            for r in result:
                status='达到 30°' if r['at_least_30'] else ('达到 15°' if r['at_least_15'] else '小于 15°')
                print(f"【最大稳定角位移】{r['axis']} 号  {r['degrees']:+.2f}°  {status}")
            print('【原始采样】',path)
        except (ValueError,TypeError,KeyError,OSError,subprocess.SubprocessError) as err:
            print('【角度复核】',str(err),'车端原始记录',self.trace)
