#!/usr/bin/env python3
"""Observe one new MissionReport and its OAK preview. Never starts a mission."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import stat
import time

ROOT = Path(__file__).resolve().parent
MAC = 'e4:5f:01:cf:19:d6'
SERIAL = 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0'
RGB = '/oakd/rgb/preview/image_raw'
DOCK = '/dock_status'
LIMIT_BYTES, RESERVE_BYTES = 240 << 20, 512 << 20
LIMIT_SECONDS, LIMIT_FRAMES, PERIOD_NS = 500, 2500, 200_000_000
REPORT_NAME = re.compile(r'mission_\d{8}T\d{12}Z\.json')
TERMINAL = ('finished', 'stopped', 'interrupted')


def verify_identity(root=ROOT, mac_path=Path('/sys/class/net/wlan0/address'),
                    ports=Path('/dev/serial/by-id')):
    identity = json.loads((root/'identity.json').read_bytes())
    arm = json.loads((root/'arm_config.json').read_bytes())
    if not (identity['wlan_mac'] == mac_path.read_text().strip() == arm['mac'] == MAC
            and os.getenv('ROS_DOMAIN_ID') == str(identity['domain']) == '96'
            and arm['serial'] == SERIAL and list(ports.glob('usb-FTDI*')) == [ports/SERIAL]
            and (ports/SERIAL).exists()):
        raise RuntimeError('第 3 组车身、ROS 域或机械臂身份不匹配')


def notify_ready(folder, path):
    """An existing, private mktemp file only. Never create, truncate or follow a link."""
    if path is None:
        return
    path = Path(path)
    if (folder.is_symlink() or path.parent.resolve() != folder.resolve()
            or not re.fullmatch(r'\.video-ready-[a-zA-Z0-9]{6,64}', path.name)):
        raise ValueError('就绪文件须由 mktemp 在 reports 内创建')
    dest = folder/path.name
    before = dest.lstat()
    if (not stat.S_ISREG(before.st_mode) or before.st_nlink != 1 or before.st_size
            or (os.name == 'posix' and (before.st_uid != os.geteuid()
                or stat.S_IMODE(before.st_mode) != 0o600))):
        raise ValueError('就绪文件必须是本人私有的普通空文件')
    flags = os.O_WRONLY | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_NONBLOCK', 0)
    fd = os.open(dest, flags | getattr(os, 'O_BINARY', 0))
    try:
        now = os.fstat(fd)
        if not os.path.samestat(before, now) or now.st_size or now.st_nlink != 1:
            raise RuntimeError('就绪文件已变化')
        if os.write(fd, b'READY\n') != 6:
            raise OSError('写入就绪信号失败')
    finally:
        os.close(fd)


class Watch:
    """Pin a single new report and accept only append-only event histories."""
    def __init__(self, folder):
        self.folder = folder
        self.old = set(self.names())
        self.since = datetime.now(timezone.utc)
        self.file = self.report = self.ready_ns = None

    def names(self):
        return {p for p in self.folder.glob('mission_*.json') if REPORT_NAME.fullmatch(p.name)}

    def poll(self):
        new = self.names() - self.old
        if not new and self.file is None:
            return None
        if len(new) != 1 or self.file and self.file not in new:
            raise RuntimeError('新任务报告数量异常或本轮报告已被替换')
        path = next(iter(new))
        if path.is_symlink() or not path.is_file() or path.stat().st_size > 1 << 20:
            raise ValueError('任务报告文件异常')
        data = json.loads(path.read_bytes())
        start = datetime.fromisoformat(data['started_utc'])
        events = data['events']
        if (start.tzinfo != timezone.utc or start < self.since or start > datetime.now(timezone.utc)
                or path.name != start.strftime('mission_%Y%m%dT%H%M%S%fZ.json')
                or data['schema'] != 1 or data['mode'] not in ('trial', 'run')
                or data['status'] not in ('running', *TERMINAL) or not isinstance(events, list)
                or data['last_phase'] != (events[-1]['phase'] if events else 'startup')):
            raise ValueError('任务报告时间、模式或状态异常')
        if self.report:
            prior = self.report['events']
            if (data['mode'] != self.report['mode'] or events[:len(prior)] != prior
                    or self.report['status'] != 'running'):
                raise RuntimeError('任务模式或历史事件已变更')
        elapsed = -1
        ready = None
        for event in events:
            t = event['elapsed_sec']
            if (not isinstance(event['phase'], str) or not math.isfinite(t)
                    or t < 0 or t < elapsed or t > 86400):
                raise ValueError('事件时间轴异常')
            elapsed = t
            if event['phase'] == 'readiness_passed':
                if ready is not None:
                    raise ValueError('同一任务重复进入就绪阶段')
                ready = t
        self.file, self.report = path, data
        self.start_ns = int(start.timestamp()) * 1_000_000_000 + start.microsecond*1000
        if ready is not None:
            self.ready_ns = self.start_ns + round(ready * 1e9)
        return data

    def phase_at(self, stamp):
        # Event times are recorded relative to MissionReport creation to millisecond precision.
        for event in reversed(self.report['events']):
            if self.start_ns + round(event['elapsed_sec'] * 1e9) <= stamp:
                return event['phase']
        return 'startup'


def disk_check(folder, size=0):
    if shutil.disk_usage(folder).free < RESERVE_BYTES + size + (4 << 20):
        raise RuntimeError('录制空间不足，保留 512 MiB 余量')


def timestamp(msg):
    stamp = msg.header.stamp
    return stamp.sec*1_000_000_000 + stamp.nanosec


def valid_image(msg, received):
    return (msg.encoding in ('bgr8', 'rgb8') and 0 < msg.width <= 1920
            and 0 < msg.height <= 1080 and msg.width*3 <= msg.step <= msg.width*3+4096
            and len(msg.data) == msg.step*msg.height
            and -400_000_000 < received - timestamp(msg) < 1_500_000_000)


def encode(msg, cv2, np):
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width*3].reshape(msg.height, msg.width, 3)
    if msg.encoding == 'rgb8':
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 86])
    if not ok:
        raise RuntimeError('JPEG 编码失败')
    return jpeg.tobytes()


class Capture:
    def __init__(self, watch):
        if watch.ready_ns is None or watch.report['status'] != 'running':
            raise RuntimeError('需等待本轮任务通过就绪检查')
        self.watch = watch
        self.folder = watch.folder/('video_' + watch.file.stem)
        disk_check(watch.folder)
        self.folder.mkdir(mode=0o700)   # An existing directory never gets reused.
        self.start = time.monotonic()
        self.last = self.last_seen = 0
        self.data = dict(schema=1, mac=MAC, serial=SERIAL, topic=RGB, mode=watch.report['mode'],
                         mission_file=watch.file.name, mission_started_utc=watch.report['started_utc'],
                         started_utc=datetime.now(timezone.utc).isoformat(), finished_utc=None,
                         status='recording', reason='', frame_count=0, frames=[], jpeg_bytes=0,
                         dropped=dict(invalid_or_stale=0, before_ready=0, out_of_order=0,
                                      source_gaps=0, encode_failed=0), throttled=0,
                         limits=dict(fps=5, seconds=LIMIT_SECONDS, frames=LIMIT_FRAMES,
                                     bytes=LIMIT_BYTES), gap_threshold_ns=2*PERIOD_NS)
        self.save()

    def save(self, status='recording', reason=''):
        report = self.watch.report
        self.data.update(events=report['events'], mission_status=report['status'],
                         mission_reason=report.get('reason', ''), status=status, reason=reason)
        if status != 'recording':
            self.data['finished_utc'] = datetime.now(timezone.utc).isoformat()
        tmp = self.folder/'index.tmp'
        tmp.write_text(json.dumps(self.data, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf8')
        tmp.replace(self.folder/'index.json')

    def limit(self):
        if time.monotonic() - self.start >= LIMIT_SECONDS or self.data['frame_count'] >= LIMIT_FRAMES:
            raise RuntimeError('达到录像时长或帧数上限')

    def add(self, msg, received, encoder):
        self.limit()
        if self.watch.report['status'] != 'running' or self.data['status'] != 'recording':
            raise RuntimeError('本轮录制已结束')
        stamp = timestamp(msg)
        drop = self.data['dropped']
        if not valid_image(msg, received):
            drop['invalid_or_stale'] += 1
            return
        if stamp < self.watch.ready_ns:
            drop['before_ready'] += 1
            return
        if stamp <= self.last_seen:
            drop['out_of_order'] += 1
            return
        if self.last_seen and stamp-self.last_seen > self.data['gap_threshold_ns']:
            drop['source_gaps'] += 1  # Observed gaps, not an inferred number of missing messages.
        self.last_seen = stamp
        if stamp - self.last < PERIOD_NS:
            self.data['throttled'] += 1
            return
        try:
            jpeg = encoder(msg)
        except Exception:
            drop['encode_failed'] += 1
            raise
        if self.data['jpeg_bytes'] + len(jpeg) > LIMIT_BYTES:
            raise RuntimeError('达到 JPEG 存储上限')
        disk_check(self.folder, len(jpeg))
        name = f"{self.data['frame_count']:06d}.jpg"
        frame = dict(file=name, stamp_ns=stamp, received_ns=received, phase=self.watch.phase_at(stamp),
                     width=msg.width, height=msg.height, bytes=len(jpeg),
                     sha256=hashlib.sha256(jpeg).hexdigest())
        with (self.folder/name).open('xb') as fp:
            fp.write(jpeg)
        with (self.folder/'frames.jsonl').open('a', encoding='utf8') as fp:
            fp.write(json.dumps(frame, ensure_ascii=False) + '\n')
        self.data['frames'].append(frame)
        self.data['frame_count'] += 1
        self.data['jpeg_bytes'] += len(jpeg)
        self.last = stamp
        if self.data['frame_count'] % 25 == 1:
            self.save()


class Feed:
    """ROS KEEP_LAST(1); callbacks and JPEG writer run on one executor thread."""
    def __init__(self):
        self.dock = self.image = self.last_rgb = None
        self.enabled = False

    def station(self, msg):
        self.dock = time.monotonic(), msg.is_docked

    def camera(self, msg):
        received = time.time_ns()
        if valid_image(msg, received):
            self.last_rgb = time.monotonic()
        if self.enabled:
            self.image = msg, received

    def check(self):
        now = time.monotonic()
        if self.dock is None or now - self.dock[0] > 3 or self.dock[1]:
            raise RuntimeError('停靠状态超时或车辆在座')
        if self.last_rgb is None or now - self.last_rgb > 4:
            raise RuntimeError('OAK RGB 预览超时')


def observe(node, spin, feed, encoder, args, signals, root=ROOT):
    folder = root/'reports'
    if folder.is_symlink():
        raise ValueError('报告目录必须在本车目录内')
    folder.mkdir(exist_ok=True)
    until = time.monotonic() + 12
    while (feed.dock is None or feed.last_rgb is None) and time.monotonic() < until:
        if signals:
            return 130
        spin(node, timeout_sec=.05)
    feed.check()
    verify_identity(root)
    disk_check(folder)
    watch = Watch(folder)
    notify_ready(folder, args.ready_file)
    print('【录像就绪】等待本轮新任务通过检查', flush=True)
    until = time.monotonic() + args.wait
    checked = 0
    capture = None
    status, reason = 'interrupted', '录像进程中断'
    try:
        while True:
            spin(node, timeout_sec=.045)
            if signals:
                reason = '收到信号 ' + str(signals[0])
                return 130
            feed.check()
            now = time.monotonic()
            if now-checked >= 1:
                verify_identity(root)
                checked = now
            report = watch.poll()
            if report and report['status'] in TERMINAL:
                status, reason = report['status'], report.get('reason', '')
                if capture is None or not capture.data['frame_count']:
                    status, reason = 'stopped', reason or '本轮结束时没有有效帧'
                    return 2
                return 0 if status == 'finished' else 2
            if capture is None:
                if now >= until:
                    raise RuntimeError('等待任务就绪超时')
                if watch.ready_ns is not None:
                    capture = Capture(watch)
                    feed.enabled = True
                    print('【开始录像】', capture.folder, flush=True)
                continue
            capture.limit()
            if feed.image:
                msg, received = feed.image
                feed.image = None
                capture.add(msg, received, encoder)
    except Exception as exc:
        status, reason = 'stopped', str(exc)
        raise
    finally:
        feed.enabled = False
        if capture:
            capture.save(status, reason)
            print('【录像索引】', capture.folder/'index.json', status,
                  capture.data['frame_count'], reason, flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', action='store_true', required=True)
    parser.add_argument('--wait', type=int, default=180)
    parser.add_argument('--ready-file', type=Path)
    args = parser.parse_args(argv)
    if not 1 <= args.wait <= 600:
        parser.error('--wait 范围为 1 到 600 秒')
    verify_identity()
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image
    from irobot_create_msgs.msg import DockStatus

    cv2.setNumThreads(1)
    signals = []
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, lambda sig, _: signals.append(sig))
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('tb4_group3_mission_video', enable_rosout=False,
                              start_parameter_services=False)
    try:
        feed = Feed()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(DockStatus, DOCK, feed.station, qos)
        node.create_subscription(Image, RGB, feed.camera, qos)
        return observe(node, rclpy.spin_once, feed, lambda msg: encode(msg, cv2, np), args, signals)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as exc:
        print('【录像停止】', exc, flush=True)
        raise SystemExit(2)
