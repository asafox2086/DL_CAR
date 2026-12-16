"""Completion and interrupted-session regressions. All hardware I/O is mocked."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import test_bottle_teach as fixtures


class Clock:
    def __init__(self):
        self.t = 0.

    def monotonic(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds
        if self.t > 60.:
            raise AssertionError('Mock operation did not terminate')


class Bus(fixtures.Bus):
    def __init__(self):
        super().__init__()
        self.operating_modes = {i: 5 if i == 15 else 3 for i in fixtures.IDS}
        self.frozen = False

    def read(self, motor, addr, size):
        limits = {20: 0, 48: 4095, 52: 0}
        if addr in limits:
            return limits[addr]
        return super().read(motor, addr, size)

    def write(self, motor, addr, size, value):
        if self.frozen and addr == 116:
            self.writes.append((motor, addr, value))
            return
        super().write(motor, addr, size, value)


class OfflineCase(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.clock, self.bus, self.station = Clock(), Bus(), Mock()
        stubs = {'rclpy': Mock(), 'rclpy.signals': SimpleNamespace(SignalHandlerOptions=None),
                 'fcntl': Mock(), 'tf2_ros': Mock(),
                 'bottle_localize': SimpleNamespace(BottleObserver=None),
                 'arm_keyboard': SimpleNamespace(Arm=None, Base=object, IDS=fixtures.IDS,
                                                 KEYS={'1': (11, 1)}, ROOT=Path(temp.name))}
        self.c = stubs['arm_control'] = fixtures.load('arm_control', stubs)
        self.c.time, self.c.emit = self.clock, Mock()
        self.c.sys = SimpleNamespace(stdin=SimpleNamespace(fileno=lambda: -1))
        self.p = stubs['bottle_pick'] = fixtures.load('bottle_pick', stubs)
        self.p.time = self.clock
        self.m = fixtures.load('mission_arm', stubs)
        self.m.time = self.clock
        self.m.boot_id = Mock(return_value='host-A')
        self.m.confirm = Mock(return_value=False)


class HomeAndAcceptance(OfflineCase):
    def teach(self, data, after=None):
        pending = list(data)

        def ready(*args):
            if not pending and after is not None and self.clock.t >= .30:
                return True, [], []
            return bool(pending), [], []

        self.c.select = SimpleNamespace(select=ready)
        self.c.os = SimpleNamespace(read=lambda *args: pending.pop(0) if pending else after)
        self.c.teach(self.bus, self.station, 'test', SimpleNamespace(name='simulated'))

    def test_no_setup_on_eof_or_cancel(self):
        self.c.setup = Mock()
        for token in (b'', b'x', b'sx', b'qx', b'qX'):
            with self.subTest(token=token), self.assertRaisesRegex(RuntimeError, '示教中止'):
                self.teach([b'1', b's', token])
        self.c.setup.assert_not_called()
        self.assertFalse(self.c.CONFIG.exists())

    def test_cancel_or_disconnect_during_first_acceptance_step(self):
        self.c.lock_positions = Mock(wraps=self.c.lock_positions)
        for token in (b'', b'sx'):
            self.bus = Bus()
            self.clock.t = 0.
            with self.subTest(token=token), self.assertRaisesRegex(RuntimeError, '验收中止'):
                self.teach([b'1', b's', b'q'], after=token)
            self.assertIn((11, 116, 2054), self.bus.writes)
            self.assertNotIn((11, 116, 1994), self.bus.writes)
            self.assertFalse(self.c.CONFIG.exists())
            self.assertFalse(self.c.CONFIG.with_suffix('.pending').exists())
        self.assertEqual(self.c.lock_positions.call_count, 2)

    def test_q_commits_once_with_recovery(self):
        self.teach([b'1', b's', b'Q'])
        saved = json.loads(self.c.CONFIG.read_bytes())
        self.assertEqual(saved['recovery']['steps'], [[11, 2024]])
        self.assertEqual(saved['home']['11'], 2024)
        self.assertEqual(len(saved['tests']), 5)
        self.assertGreaterEqual(self.clock.t, 24.)

    def test_drift_after_earlier_joint_passed(self):
        cfg = dict(home={str(i):2000 for i in fixtures.IDS},
                   limits={str(i):[1965,2035] for i in fixtures.IDS})
        self.bus.pos[14] = 2010

        def drift(bus, station, motor, target, bounds):
            bus.pos[motor] = target
            bus.pos[11] = 2013
            return target

        self.c.move = drift
        with self.assertRaisesRegex(RuntimeError, '关节 11'):
            self.c.recorded_home(self.bus, self.station, cfg)
        self.c.emit.assert_not_called()

    def test_simultaneous_bound_and_signed_jaw(self):
        goal = {str(i):2000 for i in fixtures.IDS}
        goal['15'] = -211
        self.bus.pos[11] += 12
        self.bus.pos[15] = -211
        self.c.checked_home(self.bus, self.station, goal)
        self.bus.pos[15] += 4096
        with self.assertRaisesRegex(RuntimeError, '关节 15'):
            self.c.checked_home(self.bus, self.station, goal)


class MissionCompletion(OfflineCase):
    def setUp(self):
        super().setUp()
        self.arm = object.__new__(self.m.MissionArm)
        self.arm.bus = self.bus
        self.arm.bounds = fixtures.BOUNDS
        self.arm.binding = {'serial':'simulated'}
        self.arm.pick_sha = 'mock'
        self.arm.opening = 2000
        self.arm.pick_path = [(2024, 2000, 2000, 2000, 2000)]

    def teach(self, lines, waits=0):
        stream = io.StringIO(lines)
        self.m.sys = SimpleNamespace(stdin=stream)

        def ready(*args):
            nonlocal waits
            if waits:
                waits -= 1
                return [], [], []
            return [stream], [], []

        self.m.select = SimpleNamespace(select=ready)
        with redirect_stdout(io.StringIO()):
            self.arm.teach(self.station)

    def test_waiting_pumps_and_quit_is_read_only(self):
        self.bus.sample = Mock(side_effect=AssertionError('unexpected bus access'))
        for text in ('Q\nstart\n', 'q\n', ''):
            self.teach(text, 4)
        self.assertEqual(self.station.drive.pump.call_count, 12)
        self.assertEqual(self.station.node_guard.verify.call_count, 12)
        self.assertFalse(self.m.DRAFT.exists())

    def test_record_and_save_measured_points(self):
        self.teach('START\nj 11 24\nSTEP\nSAVE .30 0\n')
        record = json.loads(self.m.CALIBRATION.read_bytes())
        self.assertEqual(record['boot_id'], 'host-A')
        self.assertEqual(record['jaw_open'], 2000)
        self.assertEqual([p['11'] for p in record['poses']], [2000, 2024])
        self.assertEqual(self.arm.load_route()[1], [11])
        self.m.confirm.assert_called_once()

    def test_wrong_session_cannot_append_or_save(self):
        self.teach('start\nQ\n')
        saved = self.m.DRAFT.read_bytes()
        self.m.boot_id.return_value = 'host-B'
        for cmd in ('step\n', 'save .30 0\n'):
            with self.assertRaisesRegex(RuntimeError, '启动标识'):
                self.teach(cmd)
        self.assertEqual(self.m.DRAFT.read_bytes(), saved)
        self.assertFalse(self.m.CALIBRATION.exists())

    def test_jaw_mismatch_or_unsafe_park_before_jog(self):
        self.teach('j 15 12\nq\n')
        self.bus.pos[15] += 11
        for cmd in ('start\n', 'j 11 24\n'):
            with self.assertRaisesRegex(RuntimeError, '开位'):
                self.teach(cmd)
        self.bus.pos[15] = 2000
        self.station.verify.side_effect = RuntimeError('station')
        with self.assertRaisesRegex(RuntimeError, 'station'):
            self.teach('j 11 24\n')
        self.assertFalse(self.m.DRAFT.exists())
        self.assertEqual(self.bus.writes, [])

    def test_frozen_servo_rejected_for_all_short_steps(self):
        self.bus.frozen = True
        for sign in (-1, 1):
            for ticks in range(6, 11):
                with self.subTest(sign=sign, ticks=ticks), self.assertRaisesRegex(RuntimeError, '未跟上'):
                    self.arm.servo_step(self.station, 11, 2000+sign*ticks)
                self.assertEqual(self.bus.writes[-3:], [(11,116,2000),(11,108,3),(11,112,3)])

    def test_small_real_change_both_directions(self):
        for target in (2006, 1996, 2004):
            self.arm.servo_step(self.station, 11, target)
            self.assertEqual(self.bus.pos[11], target)


if __name__ == '__main__':
    unittest.main()
