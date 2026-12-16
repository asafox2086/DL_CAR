"""Local-only tests with synthetic messages and disposable MissionReport folders."""
import argparse
from contextlib import redirect_stderr, redirect_stdout
import hashlib
import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch

from robot import mission_video as video
from robot.mission_report import MissionReport


def image(ns):
    sec, nanosec = divmod(ns, 1_000_000_000)
    header = Obj(stamp=Obj(sec=sec, nanosec=nanosec))
    return Obj(header=header, height=1, width=2, step=8, encoding='rgb8',
               data=bytes([1, 2, 3, 4, 5, 6, 0, 0]))


def mock_encode(msg):
    return b'synthetic-encoder-output-' + bytes(msg.data)


class MissionVideo(unittest.TestCase):
    def setUp(self):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        self.folder = self.root/'reports'
        self.folder.mkdir()
        self.ready = self.folder/'.video-ready-aBC12345'
        self.ready.touch(mode=0o600)
        self.disk = patch.object(video.shutil, 'disk_usage', return_value=Obj(free=2 << 30))
        self.disk.start()
        self.addCleanup(self.disk.stop)

    def test_explicit_start_only(self):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            video.main([])
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            video.main(['--record', '--wait', '10000'])

    def test_group_binding(self):
        (self.root/'identity.json').write_text(json.dumps(dict(wlan_mac=video.MAC, domain='96')))
        (self.root/'arm_config.json').write_text(json.dumps(dict(mac=video.MAC, serial=video.SERIAL)))
        address = self.root/'address'
        address.write_text(video.MAC)
        (self.root/video.SERIAL).touch()
        with patch.dict(os.environ, ROS_DOMAIN_ID='96'):
            video.verify_identity(self.root, address, self.root)
            (self.root/'usb-FTDI-other').touch()
            with self.assertRaises(RuntimeError):
                video.verify_identity(self.root, address, self.root)
        with patch.dict(os.environ, ROS_DOMAIN_ID='95'), self.assertRaises(RuntimeError):
            video.verify_identity(self.root, address, self.root)

    def test_ready_marker(self):
        outside = self.root/self.ready.name
        outside.touch(mode=0o600)
        for path in (outside, self.folder/'index.json', self.folder/'.video-ready-missing'):
            with self.assertRaises((OSError, ValueError)):
                video.notify_ready(self.folder, path)
        self.assertEqual(outside.read_bytes(), b'')
        video.notify_ready(self.folder, self.ready)
        self.assertEqual(self.ready.read_bytes(), b'READY\n')
        with self.assertRaises(ValueError):
            video.notify_ready(self.folder, self.ready)

    def test_skip_existing_and_pin_new(self):
        old = MissionReport(self.folder, 'run')
        watch = video.Watch(self.folder)
        old.mark('readiness_passed')
        self.assertIsNone(watch.poll())
        time.sleep(.002)
        report = MissionReport(self.folder, 'trial')
        watch.poll()
        with self.assertRaises(RuntimeError):
            video.Capture(watch)
        report.mark('readiness_passed')
        report.mark('searching')
        watch.poll()
        self.assertIsNotNone(watch.ready_ns)
        self.assertEqual(watch.file, report.path)
        report.record['events'][0]['phase'] = 'other'
        report._save()
        with self.assertRaises(RuntimeError):
            watch.poll()

    def test_ambiguous_or_changed_report(self):
        watch = video.Watch(self.folder)
        one = MissionReport(self.folder, 'trial')
        watch.poll()
        time.sleep(.002)
        MissionReport(self.folder, 'run')
        with self.assertRaises(RuntimeError):
            watch.poll()
        one.path.unlink()
        with self.assertRaises(RuntimeError):
            watch.poll()

    def capture(self):
        watch = video.Watch(self.folder)
        self.report = MissionReport(self.folder, 'run')
        self.report.mark('readiness_passed')
        self.report.mark('searching')
        watch.poll()
        return video.Capture(watch)

    def test_frames_and_journal(self):
        cap = self.capture()
        t = cap.watch.ready_ns + 5_000_000
        for ns in [cap.watch.ready_ns-1, t, t, t+10, t+700_000_000]:
            cap.add(image(ns), ns+123, mock_encode)
        cap.add(image(t), t+2_000_000_000, mock_encode)
        self.report.finish('finished')
        cap.watch.poll()
        cap.save('finished')
        data = json.loads((cap.folder/'index.json').read_bytes())
        self.assertEqual(data['mission_file'], self.report.path.name)
        self.assertEqual(data['frame_count'], 2)
        self.assertEqual(data['throttled'], 1)
        for key in ('before_ready', 'out_of_order', 'source_gaps', 'invalid_or_stale'):
            self.assertEqual(data['dropped'][key], 1)
        self.assertEqual(data['frames'], [json.loads(line) for line in
                                         (cap.folder/'frames.jsonl').read_bytes().splitlines()])
        first = data['frames'][0]
        self.assertEqual((first['file'], first['phase'], first['stamp_ns'], first['received_ns']),
                         ('000000.jpg', 'searching', t, t+123))
        self.assertEqual(hashlib.sha256((cap.folder/first['file']).read_bytes()).hexdigest(),
                         first['sha256'])
        with self.assertRaises(RuntimeError):
            cap.add(image(t), t, mock_encode)

    def test_limits_before_write(self):
        cap = self.capture()
        t = cap.watch.ready_ns+50_000_000
        with patch.object(video, 'LIMIT_BYTES', 1), self.assertRaises(RuntimeError):
            cap.add(image(t), t, mock_encode)
        with patch.object(video, 'LIMIT_FRAMES', 0), self.assertRaises(RuntimeError):
            cap.limit()
        with patch.object(video, 'LIMIT_SECONDS', 0), self.assertRaises(RuntimeError):
            cap.limit()
        with patch.object(video.shutil, 'disk_usage', return_value=Obj(free=20)), self.assertRaises(RuntimeError):
            cap.add(image(t+300_000_000), t+300_000_000, mock_encode)
        self.assertFalse(list(cap.folder.glob('*.jpg')))

    def test_dock_or_rgb_not_fresh(self):
        feed = video.Feed()
        feed.camera(image(time.time_ns()))
        self.assertIsNone(feed.image)
        feed.station(Obj(is_docked=True))
        with self.assertRaises(RuntimeError):
            feed.check()
        feed.station(Obj(is_docked=False))
        feed.check()
        feed.dock = time.monotonic()-4, False
        with self.assertRaises(RuntimeError):
            feed.check()
        feed.station(Obj(is_docked=False))
        feed.last_rgb -= 5
        with self.assertRaises(RuntimeError):
            feed.check()

    def loop(self, end):
        args = argparse.Namespace(wait=2, ready_file=self.ready)
        signals = []
        feed = video.Feed()
        steps = iter(range(5))

        def spin(node, timeout_sec):
            step = next(steps)
            feed.station(Obj(is_docked=False))
            feed.camera(image(time.time_ns()))
            if step == 1:
                self.assertEqual(self.ready.read_bytes(), b'READY\n')
                self.report = MissionReport(self.folder, 'trial')
                self.report.mark('readiness_passed')
                self.report.mark('searching')
            elif step == 2:
                # A wall clock read can share a coarse Windows time tick with
                # report creation. Model one frame 100 ms past readiness.
                start=video.datetime.fromisoformat(self.report.record['started_utc'])
                elapsed=self.report.record['events'][0]['elapsed_sec']
                stamp=int(start.timestamp())*10**9+start.microsecond*1000+round(elapsed*1e9)+100_000_000
                with patch.object(video.time,'time_ns',return_value=stamp+10_000_000):
                    feed.camera(image(stamp))
            elif step == 3:
                if end == 'signal':
                    signals.append(15)
                elif end == 'on_dock':
                    feed.station(Obj(is_docked=True))
                else:
                    self.report.finish(end)

        with patch.object(video, 'verify_identity'), redirect_stdout(io.StringIO()):
            return video.observe(None, spin, feed, mock_encode, args, signals, self.root)

    def index(self):
        return json.loads(next(self.folder.glob('video_*/index.json')).read_bytes())

    def test_terminal_report_auto_exit(self):
        self.assertEqual(self.loop('finished'), 0)
        data = self.index()
        self.assertEqual((data['status'], data['mission_status'], data['frame_count']),
                         ('finished', 'finished', 1))

    def test_stop_and_interrupt(self):
        self.assertEqual(self.loop('signal'), 130)
        self.assertEqual(self.index()['status'], 'interrupted')

    def test_dock_change_stops_before_frame(self):
        with self.assertRaises(RuntimeError):
            self.loop('on_dock')
        self.assertEqual((self.index()['status'], self.index()['frame_count']), ('stopped', 1))


if __name__ == '__main__':
    unittest.main()
