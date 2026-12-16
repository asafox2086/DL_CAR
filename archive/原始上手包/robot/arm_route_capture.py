#!/usr/bin/env python3
"""Measure joint feedback during an existing supervised jog, or take a read-only snapshot.

Trace files are evidence for commissioning, never executable paths. The active
arm configuration, its limits and the boot service are deliberately separate.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import time
import sys

IDS = (11, 12, 13, 14, 15)
MAX_SAMPLES = 16000


def digest(data):
    return hashlib.sha256(data).hexdigest()


def pose(row):
    return [row[i]['pos'] for i in IDS]


def pack(row, elapsed):
    return dict(t=round(elapsed, 4), ticks=pose(row),
                goal=[row[i]['goal'] for i in IDS],
                current=[row[i]['current_ticks'] for i in IDS],
                voltage=[row[i]['voltage'] for i in IDS],
                enabled=[row[i]['torque'] for i in IDS],
                errors=[row[i]['error'] for i in IDS])


def compare(cfg, ticks):
    if len(ticks) != 5 or not all(type(v) is int for v in ticks):
        raise ValueError('五轴编码器数据格式错误')
    result = []
    for i, value in zip(IDS, ticks):
        key = str(i)
        lo, hi = cfg['limits'][key]
        target = cfg['home'][key]
        result.append(dict(id=i, actual=value, home=target, limits=[lo, hi],
                           in_range=lo <= value <= hi,
                           reference='signed_gripper' if i == 15 else 'joint'))
    return result


def summarize(rows, cfg, reason):
    if not rows:
        raise ValueError('采样为空')
    # Capture observed waypoints only. Noise under four counts stays in the
    # raw stream. Ambiguous multi-joint changes require independent review.
    start = rows[0]['ticks']
    anchor = start[:]
    measured, issues = [], set()
    last = None
    for index, row in enumerate(rows):
        if (len(row['ticks']) != 5 or any(type(v) is not int for v in row['ticks'])
                or not all(len(row[k]) == 5 for k in ('enabled','errors','voltage','current','goal'))):
            raise ValueError('采样缺少五轴数据')
        if last is not None and not 0 <= row['t'] - last <= .50:
            issues.add('sample_gap')
        last = row['t']
        if any(row['errors']) or not all(row['enabled']):
            issues.add('servo_state')
        if any(not 11.0 <= v <= 13.5 for v in row['voltage']):
            issues.add('supply')
        changed = [(i, v-anchor[j]) for j,(i,v) in enumerate(zip(IDS, row['ticks']))
                   if abs(v-anchor[j]) >= 4]
        if len(changed) > 1:
            issues.add('multiple_axes')
        if changed:
            for axis, delta in changed:
                if abs(delta) > (24 if axis == 15 else 44):
                    issues.add('sample_jump')
            measured.append(dict(sample=index, time=row['t'], ticks=row['ticks'][:],
                                 changed_ids=[i for i,_ in changed]))
            anchor = row['ticks'][:]
    tail = rows[-5:]
    if len(tail) < 5 or any(max(v)-min(v)>2 for v in zip(*(r['ticks'] for r in tail))):
        issues.add('unstable_endpoint')
    if len(rows) < 5 or any(max(v)-min(v)>2 for v in zip(*(r['ticks'] for r in rows[:5]))):
        issues.add('unstable_origin')
    if reason != 'completed':
        issues.add(reason)
    end = compare(cfg,rows[-1]['ticks'])
    if not all(x['in_range'] for x in end):
        issues.add('outside_recorded_home')
    if not measured:
        issues.add('stationary')
    return dict(origin=start, last=rows[-1]['ticks'], end_check=end, count=len(rows),
                changes=measured, review=sorted(issues), usage='observation_only')


class Recorder:
    def __init__(self, clock=time.monotonic):
        self.clock=clock
        self.started=clock()
        self.rows=[]
        self.full=False

    def add(self, data):
        if len(self.rows) < MAX_SAMPLES:
            self.rows.append(pack(data,self.clock()-self.started))
        else:
            self.full=True

    def save(self, folder, cfg_bytes, modes, outcome):
        config=json.loads(cfg_bytes)
        folder.mkdir(parents=True,exist_ok=True)
        now=datetime.now(timezone.utc)
        name='arm_trace_'+now.strftime('%Y%m%dT%H%M%S%fZ')+'.json'
        data=dict(schema=1,finished_utc=now.isoformat(),mac=config['mac'],
                  serial=config['serial'],config_sha256=digest(cfg_bytes),
                  operating_modes=modes,samples=self.rows,
                  summary=summarize(self.rows,config,'limit_reached' if self.full else outcome))
        path=folder/name
        with path.open('x',encoding='utf8') as fp:
            json.dump(data,fp,ensure_ascii=False,allow_nan=False)
            fp.write('\n')
        return path,data['summary']


class ObservedBus:
    """Interface wrapper. The existing keyboard controller owns all commands."""
    def __init__(self, bus, recorder):
        self.bus=bus
        self.recorder=recorder

    def __getattr__(self, key):
        return getattr(self.bus,key)

    def sample(self, *args, **kwargs):
        data=self.bus.sample(*args,**kwargs)
        self.recorder.add(data)
        return data


def run(record=False,return_guide=False):
    if return_guide and not record:
        raise ValueError('辅助归位需要记录当前会话')
    import fcntl
    import arm_control as c
    from irobot_create_msgs.msg import DockStatus, HazardDetectionVector
    from rclpy.qos import qos_profile_sensor_data
    mac,device=c.identity(),c.port()
    if mac!='e4:5f:01:cf:19:d6' or device.name!='usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0':
        raise RuntimeError('第 3 组实车身份校验失败')
    c.rclpy.init(signal_handler_options=c.SignalHandlerOptions.NO)
    station=c.Station()
    latest={}
    def update(key,ok):
        latest[key]=(time.monotonic(),ok)
    class Guard:
        def verify(self):
            station.verify()
            if record:
                for key,age in [('dock',3.),('hazards',1.2)]:
                    if key not in latest or not latest[key][1] or time.monotonic()-latest[key][0]>age:
                        raise RuntimeError('停靠与现场状态校验失败 '+key)
    guard=Guard()
    try:
        if record:
            station.node.create_subscription(DockStatus,'/dock_status',
                lambda m:update('dock',not m.is_docked),qos_profile_sensor_data)
            station.node.create_subscription(HazardDetectionVector,'/hazard_detection',
                lambda m:update('hazards',not m.detections),qos_profile_sensor_data)
        station.ready()
        until=time.monotonic()+4.
        while record and len(latest)<2 and time.monotonic()<until:
            c.rclpy.spin_once(station.node,timeout_sec=.1)
        guard.verify()
        with (c.ROOT/'keyboard.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            arm=c.Arm(device)
            trace=Recorder()
            status='interrupted'
            raw=None
            try:
                cfg=c.load_config(mac,device,arm)
                raw=c.CONFIG.read_bytes()
                if cfg!=json.loads(raw):
                    raise RuntimeError('本车标定文件发生变化')
                observed=ObservedBus(arm,trace)
                def settle():
                    for _ in range(10):
                        guard.verify()
                        observed.sample(require_torque=record)
                        time.sleep(.06)
                settle()
                c.emit('【起点】实测与登记范围',axes=compare(cfg,trace.rows[-1]['ticks']))
                if record:
                    if any(max(v)-min(v)>2 for v in zip(*(r['ticks'] for r in trace.rows))):
                        raise RuntimeError('起点正在变化')
                    if any(min(row['voltage'])<11.0 for row in trace.rows):
                        raise RuntimeError('供电需先复核')
                    if not sys.stdin.isatty():
                        # The Windows relay uses a pipe and waits for the ready line.
                        # No buffered input should predate a fresh operator action.
                        import select
                        if select.select([sys.stdin],[],[],0)[0]:
                            raise RuntimeError('清空预输入后重新开始')
                    if return_guide:
                        from group3_ready import make_limiter
                        c.manual_jog(observed,guard,return_limiter=make_limiter(cfg))
                    else:
                        c.manual_jog(observed,guard)
                    settle()
                    c.emit('【结束位置】实测与登记范围',axes=compare(cfg,trace.rows[-1]['ticks']))
                    status='completed'
                else:
                    status='snapshot'
            except BaseException:
                if record and arm.motion_started:
                    c.lock_positions(arm)
                raise
            finally:
                arm.port.closePort()
                if raw and trace.rows:
                    if raw!=c.CONFIG.read_bytes():
                        status='binding_changed'
                    path,summary=trace.save(c.ROOT/'reports',raw,arm.operating_modes,status)
                    c.emit('【路径观测】',file=path.name,count=summary['count'],
                           changes=len(summary['changes']),review=summary['review'])
    finally:
        station.node.destroy_node()
        c.rclpy.try_shutdown()


if __name__=='__main__':
    import signal
    cli=argparse.ArgumentParser(description=__doc__)
    options=cli.add_mutually_exclusive_group()
    options.add_argument('--record-keys',action='store_true')
    options.add_argument('--return-guide',action='store_true')
    args=cli.parse_args()
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    try:
        run(args.record_keys or args.return_guide,args.return_guide)
    except (KeyboardInterrupt,RuntimeError,OSError,ValueError,KeyError) as error:
        print('【停止】',str(error) or '会话已结束',flush=True)
        raise SystemExit(2)
