"""Offline unit tests for the mission gates. All inputs are synthetic.

Run beside run_modules.ps1 with Python -B -m unittest test_mission_offline.
Only NumPy and the standard library are required. No ROS node, network,
terminal, motor driver or production data directory is opened. All files
created by the tests are scoped to a fresh temporary directory.
"""
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np


ROBOT = Path(__file__).resolve().parent / 'robot'
IDS = tuple(range(11, 16))
BOUNDS = {n: (100, 3000) for n in IDS}
STOWED = (1000, 1000, 1000, 1000, 500)
HOVER = (1000, 1020, 1000, 1000, 500)
AREA = (-2., -2., 2., 2.)
DROP = (0.5, 0.5, 1.5, 1.5)
RELEASE = (0.30, 0.0)
BINDING = {'fixture': 'unit-test-only'}


def blocked(*args, **kwargs):
    raise AssertionError('Hardware and transport are unavailable in offline tests')


def load_modules(folder):
    """Import real logic by path with isolated ROS / peripheral boundaries."""
    def stub(name, **attrs):
        mod = types.ModuleType(name)
        vars(mod).update(attrs)
        sys.modules[name] = mod
        return mod

    def load(name):
        spec = importlib.util.spec_from_file_location(name, ROBOT / (name + '.py'))
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
        return mod

    with patch.dict(sys.modules):
        stub('fcntl', flock=blocked)
        stub('rclpy', init=blocked, spin_once=blocked)
        stub('rclpy.signals', SignalHandlerOptions=object)
        stub('tf2_ros')
        stub('arm_control', ROOT=folder, IDS=IDS, Arm=blocked, Station=blocked,
             emit=lambda *a, **kw: None, hold=blocked, identity=blocked,
             load_config=blocked, move=blocked, port=blocked)
        stub('auto_survey', ROOT=folder, Survey=object, corridor_clear=blocked,
             heading=blocked, stop=blocked, verify_identity=blocked,
             wrap=lambda a: math.atan2(math.sin(a), math.cos(a)))
        stub('bottle_localize', BottleObserver=blocked, timestamp=lambda s: s)
        stub('bottle_approach', finish_approach=blocked)
        load('patrol_frontier')
        load('patrol_region')
        plan = load('mission_plan')
        report = load('mission_report')
        pick = load('bottle_pick')
        arm = load('mission_arm')
        mission = load('bottle_mission')
        mission.subprocess = types.SimpleNamespace(run=blocked)
        return plan, report, pick, arm, mission


def setUpModule():
    global plan, report, pick, arm, mission
    tmp = tempfile.TemporaryDirectory(prefix='offline-test-')
    unittest.addModuleCleanup(tmp.cleanup)
    plan, report, pick, arm, mission = load_modules(Path(tmp.name))


def pose(values):
    return {str(n): v for n, v in zip(IDS, values)}


def record(*poses, release=RELEASE):
    return dict(version=1, binding=BINDING, pick_sha='fixture',
                release=list(release), poses=[pose(v) for v in poses])


def grid(cells=None):
    if cells is None:
        cells = np.zeros((80, 80), dtype=np.int8)
    return plan.Grid(cells, {'res': .05, 'origin': (-2., -2., 0.)}, AREA)


class RouteTests(unittest.TestCase):
    def test_round_trip_order(self):
        bend = (1000, 1020, 1010, 1000, 500)
        route, motors, release = arm.route_record(
            record(STOWED, HOVER, bend), BOUNDS, bend, 500)
        self.assertEqual(route, [STOWED, HOVER, bend])
        self.assertEqual(motors, [12, 13])
        self.assertEqual(release, list(RELEASE))

    def test_release_outside_envelope(self):
        for xy in ((.19, 0), (.55, 0), (.3, .21), (.3, math.nan), (.2,)):
            with self.subTest(xy=xy), self.assertRaises(ValueError):
                arm.route_record(record(STOWED, HOVER, release=xy), BOUNDS, HOVER, 500)

    def test_rejects_incomplete_or_wrong_endpoint(self):
        for route in (record(STOWED), record(HOVER, STOWED),
                      record(*([STOWED, HOVER] * 41))):
            with self.subTest(n=len(route['poses'])), self.assertRaises(ValueError):
                arm.route_record(route, BOUNDS, HOVER, 500)

    def test_rejects_simultaneous_axes_bad_step_or_jaw_drift(self):
        for x in ((1020, 1020, 1000, 1000, 500), (1000, 1005, 1000, 1000, 500),
                  (1000, 1065, 1000, 1000, 500), (1000, 1020, 1000, 1000, 511)):
            with self.subTest(x=x), self.assertRaises(ValueError):
                arm.route_record(record(STOWED, x), BOUNDS, x, 500)

    def test_rejects_changed_pick_profile_and_servo_binding(self):
        a = object.__new__(arm.MissionArm)
        a.binding, a.pick_sha = BINDING, 'fixture'
        a.bounds, a.pick_path, a.opening = BOUNDS, [HOVER], 500
        with tempfile.TemporaryDirectory() as tmp, patch.object(
                arm, 'CALIBRATION', Path(tmp) / 'simulation.json'):
            data = record(STOWED, HOVER)
            pick.save_record(arm.CALIBRATION, data)
            self.assertEqual(a.load_route()[1], [12])
            self.assertEqual(a.binding_record()['route_sha'], arm.digest(arm.CALIBRATION))
            for change in ({'pick_sha': 'different'}, {'binding': {'fixture': 'other'}}):
                pick.save_record(arm.CALIBRATION, {**data, **change})
                with self.assertRaises(RuntimeError):
                    a.load_route()

    def test_loaded_supply_and_position_limits(self):
        a = object.__new__(arm.MissionArm)
        a.opening = 500
        row = {n: dict(pos=p, voltage=11.) for n, p in zip(IDS, STOWED)}
        a.bus = Mock()
        a.bus.sample.return_value = row
        self.assertEqual(a.sample(STOWED), row)
        a.bus.sample.assert_called_with(require_torque=True)
        for motor, overrides in [(12, {'voltage': 10.9}), (12, {'pos': 1015}),
                                 (15, {'pos': 513})]:
            with patch.dict(row[motor], overrides), self.assertRaises(RuntimeError):
                a.sample(STOWED)


class PlanningTests(unittest.TestCase):
    def test_rectangle_extents_and_margins(self):
        self.assertEqual(plan.rectangle([2, 2, -2, -2]), AREA)
        for case in ([0, 0, .79, 1], [0, 0, 1, 8.1], [0, 0, math.inf, 1]):
            with self.assertRaises(ValueError):
                plan.rectangle(case)
        self.assertFalse(plan.inside(DROP, (.55, .6), .12))
        self.assertTrue(plan.inside(DROP, (.8, .8), .12))

    def test_robot_to_world_round_trip(self):
        base, pt = (.12, -.42, math.pi / 2), (.3, .08)
        world = plan.local_to_world(base, pt)
        np.testing.assert_allclose(world, (.04, -.12))
        np.testing.assert_allclose(plan.world_to_local(base, world), pt)

    def test_start_unknown_or_occupied_blocks_planning(self):
        for value in (-1, 21, 100):
            cells = np.zeros((80, 80), np.int8)
            cells[40, 45] = value
            g = grid(cells)
            self.assertFalse(g.safe((0, 0)))
            with self.assertRaises(RuntimeError):
                g.from_robot((0, 0))

    def test_unknown_barrier_disconnects_drop_zone(self):
        cells = np.zeros((80, 80), np.int8)
        cells[:, 40] = -1
        g = grid(cells)
        self.assertFalse(g.segment_safe((-1., 0), (1., 0)))
        with self.assertRaises(RuntimeError):
            g.next_waypoint((-1., 0), (1., 0))
        with self.assertRaises(RuntimeError):
            g.drop_point((-1., 0), DROP, RELEASE)

    def test_reachable_drop_requires_both_parking_and_landing(self):
        g = grid()
        start = (0., 0., 0.)
        target = g.drop_point(start, DROP, RELEASE)
        self.assertTrue(g.drop_safe(target, DROP, RELEASE))
        self.assertFalse(g.drop_safe((1.4, 1., 0.), DROP, RELEASE))
        step = g.next_waypoint(start, target[:2])
        self.assertTrue(g.segment_safe(start, step))
        self.assertLessEqual(math.dist(start[:2], step), .25)


class StoppedScanTests(unittest.TestCase):
    def check_scans(self, stamps, offsets, drift=0):
        timer = types.SimpleNamespace(monotonic=Mock(side_effect=np.arange(0., 10., .1)),
                                      sleep=lambda _: None)
        drive = Mock(odom=(0., 0., 0.))
        drive.readiness.return_value = None
        times = iter(stamps)

        def pump():
            drive.scan = next(times, stamps[-1])
            drive.odom = (drift, 0., 0.)

        drive.pump.side_effect = pump
        drive.points.return_value = [(.3, y) for y in offsets]
        with patch.object(mission, 'time', timer):
            mission.stationary_bottle(drive, {'x': .3, 'y': 0.})
        return drive.pump.call_count

    def test_three_fresh_scans_four_beams(self):
        self.assertEqual(self.check_scans([1, 2, 3], [-.012, -.004, .004, .012]), 3)

    def test_duplicates_and_sparse_beams_rejected(self):
        with self.assertRaises(RuntimeError):
            self.check_scans([1, 1, 2], [-.012, -.004, .004, .012])
        with self.assertRaises(RuntimeError):
            self.check_scans([1, 2, 3], [-.012, .012])

    def test_vehicle_drift_stops_check(self):
        with self.assertRaisesRegex(RuntimeError, '车身移动'):
            self.check_scans([1, 2, 3], [-.012, -.004, .004, .012], .01)


class MissionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix='mock-mission-')
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.zones = self.folder / 'simulated-zones.json'
        self.approval = self.folder / 'simulated-approval.json'
        for name, value in [('ZONES', self.zones), ('APPROVAL', self.approval),
                            ('BottleObserver', Mock()), ('vision_ready', Mock())]:
            patcher = patch.object(mission, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.config = dict(area=AREA, drop=DROP, map_source='offline-map')
        pick.save_record(self.zones, self.config)
        self.drive = Mock(map_source='offline-map', odom=(0., 0., 0.), travel=0.)
        self.drive.pose.return_value = self.drive.odom
        self.drive.points.return_value = [(1., 1.)]
        self.drive.plan.return_value = grid()
        self.arm = Mock(pick={'target': {'x': .30, 'y': 0.}})
        self.route = ([STOWED, HOVER], [12], RELEASE)
        self.arm.load_route.return_value = self.route
        self.arm.binding_record.return_value = {'fixture': 'synthetic-test-record'}

    def cycle(self, mode, event=None):
        args = types.SimpleNamespace(mode=mode)
        mission.cycle(self.drive, self.arm, args, event or Mock())

    def test_stale_map_source_or_invalid_zone_stops_before_arm(self):
        for change in ({'map_source': 'stale-session'}, {'drop': [1., 1., 3., 3.]}):
            pick.save_record(self.zones, {**self.config, **change})
            with self.assertRaises(RuntimeError):
                self.cycle('check')
        self.arm.load_route.assert_not_called()
        self.drive.start_publishing.assert_not_called()

    def test_run_requires_matching_trial(self):
        with self.assertRaisesRegex(RuntimeError, 'MissionTrial'):
            self.cycle('run')
        pick.save_record(self.approval, {'fixture': 'changed-path'})
        with self.assertRaisesRegex(RuntimeError, 'MissionTrial'):
            self.cycle('run')
        self.drive.start_publishing.assert_not_called()

    def test_near_target_acceptance_window(self):
        for x, y in [(.275, .075), (.325, -.075)]:
            self.arm.pick['target'] = {'x': x, 'y': y}
            self.cycle('check')
        self.assertEqual(mission.vision_ready.call_count, 2)
        for x, y in [(.274, 0.), (.326, 0.), (.30, .076)]:
            self.arm.pick['target'] = {'x': x, 'y': y}
            with self.assertRaises(RuntimeError):
                self.cycle('check')
        self.drive.start_publishing.assert_not_called()

    def test_near_obstacle_blocks_before_drive(self):
        self.drive.points.return_value = [(.31, 0.)]
        with self.assertRaises(RuntimeError):
            self.cycle('trial')
        self.drive.start_publishing.assert_not_called()

    def test_drop_area_detection_is_excluded(self):
        self.drive.plan.return_value = Mock()
        self.drive.plan.return_value.patrol_point.return_value = None
        with patch.object(mission, 'face'), patch.object(
                mission, 'sight', return_value=((.95, 1.), {})):
            ok = mission.handle_bottle(self.drive, self.arm, None, AREA, DROP,
                                       *self.route, True, BINDING)
        self.assertFalse(ok)
        self.arm.traverse.assert_not_called()
        self.assertFalse(self.approval.exists())

    def test_declined_delivery_cannot_save_approval(self):
        # Exercise only the refusal branch. There is no valid robot binding.
        with patch.object(mission, 'sight', return_value=((.60, 0.), {})), \
                patch.object(mission, 'line_up'), patch.object(mission, 'Parked'), \
                patch.object(mission, 'motion'), patch.object(mission, 'carry_and_drop'), \
                patch.object(mission, 'confirm', side_effect=[True, True, False]), \
                patch.object(mission, 'save_record') as save:
            with self.assertRaisesRegex(RuntimeError, '落点'):
                mission.handle_bottle(self.drive, self.arm, None, AREA, DROP,
                                      *self.route, True, BINDING)
            save.assert_not_called()
        self.assertFalse(self.approval.exists())

    def test_recorded_milestones_and_three_cycle_cap(self):
        pick.save_record(self.approval, self.arm.binding_record())
        log = report.MissionReport(self.folder, 'run')
        with patch.object(mission, 'handle_bottle', return_value=True) as simulated, \
                patch.object(mission.subprocess, 'run', return_value=types.SimpleNamespace(
                    returncode=1)):
            self.cycle('run', log.mark)
        self.assertEqual(simulated.call_count, 3)
        log.finish('finished')
        saved = json.loads(log.path.read_bytes())
        events = saved['events']
        self.assertEqual([v['phase'] for v in events].count('patrol_resumed'), 2)
        self.assertEqual(events[-1]['release_cycles'], 3)
        self.assertFalse(events[-1]['map_saved'])
        self.assertEqual(saved['last_phase'], 'mission_summary')
        self.assertEqual(saved['status'], 'finished')

    def test_trial_without_pick_records_cause_and_no_acceptance(self):
        log = report.MissionReport(self.folder, 'trial')
        with patch.object(mission, 'handle_bottle', return_value=False), \
                patch.object(mission.subprocess, 'run', return_value=types.SimpleNamespace(
                    returncode=0)):
            with self.assertRaises(RuntimeError) as err:
                self.cycle('trial', log.mark)
        log.finish('stopped', str(err.exception))
        data = json.loads(log.path.read_bytes())
        self.assertEqual(data['reason'], str(err.exception))
        self.assertEqual(data['events'][-1]['release_cycles'], 0)
        self.assertFalse(self.approval.exists())

    def test_atomic_report_and_download_filename(self):
        log = report.MissionReport(self.folder, 'trial')
        self.assertRegex(log.path.name, r'^mission_\d{8}T\d{12}Z\.json$')
        log.mark('simulated_phase', fixture=True)
        record = json.loads(log.path.read_bytes())
        self.assertEqual((record['schema'], record['mode'], record['status']),
                         (1, 'trial', 'running'))
        log.finish('interrupted', 'simulated interrupt')
        record = json.loads(log.path.read_bytes())
        self.assertIn('finished_utc', record)
        self.assertEqual(record['last_phase'], 'simulated_phase')
        self.assertEqual(record['reason'], 'simulated interrupt')
        self.assertEqual(record['status'], 'interrupted')
        self.assertFalse(log.path.with_suffix('.tmp').exists())


if __name__ == '__main__':
    unittest.main()

