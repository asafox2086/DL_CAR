"""Local temporary inputs only. Never launch a robot command."""
from datetime import datetime,timezone
from hashlib import sha256
import io
import contextlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch
from test_mission_offline import load_modules
import mission_export as ex
from arm_wide_keys import KeyState


class TestExport(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        d=Path(tmp.name)
        t=datetime(2020,1,1,tzinfo=timezone.utc)
        self.path=d/t.strftime('mission_%Y%m%dT%H%M%S%fZ.json')
        self.video=d/('video_'+self.path.stem)
        self.video.mkdir()
        events=[{'phase':'readiness_passed','elapsed_sec':0}]
        (self.path).write_text(json.dumps(dict(mode='trial',status='stopped',schema=1,events=events,started_utc=t.isoformat())))
        data=b'unittest'
        self.meta=dict(schema=1,mode='trial',mac=ex.MAC,serial=ex.SERIAL,status='stopped',mission_file=self.path.name,
            mission_started_utc=t.isoformat(),events=events,frame_count=2,jpeg_bytes=len(data)*2,frames=[])
        for i in range(2):
            name=f'{i:06d}.jpg'
            (self.video/name).write_bytes(data)
            self.meta['frames'].append(dict(file=name,bytes=len(data),width=640,height=480,sha256=sha256(data).hexdigest(),
              stamp_ns=int(t.timestamp())*10**9+250_000_000*i))
        self.save()

    def save(self):
        (self.video/'index.json').write_text(json.dumps(self.meta))

    def test_report_links(self):
        self.assertEqual(ex.check(self.path)[1]['status'],'stopped')
        for k,v in [('serial','wrong'),('status','recording'),('events',[]),('mission_file','other'),('frame_count',4)]:
            with patch.dict(self.meta,{k:v}):
                self.save()
                with self.assertRaises(ValueError):ex.check(self.path)

    def test_duplicate_time(self):
        self.meta['frames'][1]['stamp_ns']=self.meta['frames'][0]['stamp_ns']
        self.save()
        with self.assertRaises(ValueError):ex.check(self.path)

    def test_corrupted(self):
        (self.video/'000000.jpg').write_bytes(b'modified')
        with self.assertRaises(ValueError):ex.check(self.path)

    def test_only_frame_names(self):
        self.meta['frames'][0]['file']='../frame.jpg'
        self.save()
        with self.assertRaises(ValueError):ex.check(self.path)

    def test_cancel_and_accept_are_distinct(self):
        keys=KeyState()
        self.assertEqual(keys.update(SimpleNamespace(vk=0x43,modifiers=8,down=True),1),b'x')
        self.assertEqual(keys.update(SimpleNamespace(vk=0x51,modifiers=0,down=True),1),b'q')
        self.assertIsNone(keys.update(SimpleNamespace(vk=0x51,modifiers=8,down=True),1))

    def test_zone_input_pump(self):
        *_,mission=load_modules(self.path.parent)
        drive=Mock()
        with patch.object(mission,'select',SimpleNamespace(select=Mock(side_effect=[([],[],[]),([1],[],[])]))), \
             patch.object(mission.sys,'stdin',io.StringIO('-1 -1 1 1\n')),contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(tuple(mission.ask_rect('area',drive)),(-1.,-1.,1.,1.))
        self.assertGreaterEqual(drive.pump.call_count,3)

    def test_map_change(self):
        *_,mission=load_modules(self.path.parent)
        drive=Mock()
        drive.readiness.return_value=None
        drive.map_source='A'
        drive.map_key.return_value='B'
        with patch.object(mission,'ask_rect',return_value=(0,0,1,1)),patch.object(mission,'save_record') as save:
            with self.assertRaises(RuntimeError):mission.zones(drive,(0,0,0))
            save.assert_not_called()
