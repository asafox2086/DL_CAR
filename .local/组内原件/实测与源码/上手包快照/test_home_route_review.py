"""Read-only record fixtures, with temporary mutated copies for negative tests."""
from contextlib import redirect_stdout, redirect_stderr
import io
import json
from pathlib import Path
import tempfile
import unittest

import home_route_review as h


TRACE = 'arm_trace_20261212T090700729827Z.json'
DIGEST = 'f9b1704b4e746ce30cc01e7f4d156a4dbcbbe3e45e8390b532d5c8d1bf742f4f'


def evidence_files():
    here = Path(__file__).resolve().parent
    for parent in (here, *here.parents):
        folder = parent/'小车实验证据'/'109_20261212'
        if (folder/'arm_config.json').is_file():
            trace = folder/'joint_check_01'/TRACE
            if not trace.is_file():
                trace = here/'arm_observations'/TRACE
            return folder/'arm_config.json', trace
    raise FileNotFoundError('109_20261212/arm_config.json')


class EvidenceReview(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config, cls.trace = evidence_files()
        doc, sha = h.load(cls.trace)
        if sha != DIGEST:
            raise ValueError('原始测试样本散列不符')
        cls.cfg = h.load(cls.config)[0]
        cls.raw = cls.trace.read_bytes()

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)
        self.doc = json.loads(self.raw)
        self.rows = self.doc['samples']

    def check_doc(self):
        return h.audit_one(self.trace, 'fixture', self.doc, self.cfg)[1]

    def write_fixture(self, name):
        path = self.folder/name
        path.write_text(json.dumps(self.doc), encoding='utf8')
        return path

    def test_archived_trace(self):
        report = h.review(self.config, [self.trace, self.trace])
        self.assertEqual(report['trace_count'], 1)
        self.assertEqual(report['duplicate_count'], 1)
        self.assertEqual(report['config_sha256'], h.ORIGINAL)
        self.assertFalse(report['motion_authorized'])
        self.assertFalse(set(report) & {'home', 'steps', 'limits', 'recovery', 'waypoints'})
        trace, = report['traces']
        self.assertEqual(trace['sha256'], DIGEST)
        self.assertEqual(trace['hash_status'], 'archive_match')
        self.assertEqual(trace['sample_count'], 253)
        self.assertTrue(trace['origin_stable'] and trace['end_stable'])
        self.assertEqual(trace['gaps'], [])
        self.assertEqual((trace['step_count'],trace['steps_followed']), (8,7))
        self.assertEqual(trace['peak_abs_current_ticks'][2], 120)
        self.assertEqual([(v['first_index'],v['last_index']) for v in trace['observed_ranges']],
                         [(0,56),(68,252)])
        steps = trace['segments'][1:-1]
        self.assertEqual([v['axis'] for v in steps], [13]*8)
        self.assertEqual([v['final_error_ticks'] for v in steps], [10,13,12,12,14,14,13,15])
        self.assertEqual(steps[-1]['issues'], ['step_following_unconfirmed'])
        self.assertEqual(trace['unresolved_ranges'], [
            dict(first_index=57,last_index=67,reasons=['step_following_unconfirmed'])])
        hold = trace['segments'][-1]
        self.assertEqual(hold['kind'], 'hold_observed')
        self.assertTrue(hold['stable_tail'])
        self.assertEqual((hold['recorded_goal_ticks'],hold['final_error_ticks']), (2096,4))
        self.assertEqual([d['distance_deg'] for d in report['latest_distance']],
                         [24.9609,22.4121,16.9629,25.4004,None])
        self.assertEqual(trace['distance_end'][2]['distance_to_interval_ticks'], 158)
        self.assertEqual(trace['distance_end'][4]['raw_difference_ticks'], 4241)
        self.assertFalse(trace['distance_end'][4]['inside_raw_interval'])

    def test_no_alignment_across_gripper_turn(self):
        # 3885 is congruent to -211 under modulo 4096.
        for row in self.rows:
            row['ticks'][4] = row['goal'][4] = 3885
        for key in ('origin','last'):
            self.doc['summary'][key][4] = 3885
        self.doc['summary']['end_check'][4]['actual'] = 3885
        grip = self.check_doc()['distance_end'][4]
        self.assertFalse(grip['inside_raw_interval'])
        self.assertEqual(grip['raw_difference_ticks'], 4096)
        self.assertIsNone(grip['distance_deg'])

    def test_identity_and_configuration(self):
        changed = self.folder/'other.json'
        changed.write_bytes(self.config.read_bytes() + b' ')
        with self.assertRaises(ValueError):
            h.review(changed,[self.trace])
        for key in ('serial','mac','config_sha256','operating_modes','finished_utc'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.doc = json.loads(self.raw)
                self.doc[key] = 'unrelated'
                self.check_doc()
        self.doc = json.loads(self.raw)
        self.doc['summary']['end_check'][1]['actual'] += 1
        with self.assertRaises(ValueError):
            self.check_doc()

    def test_archived_filename_hash_mismatch(self):
        changed = self.folder/TRACE
        changed.write_bytes(self.raw + b' ')
        with self.assertRaises(ValueError):
            h.review(self.config, [changed])

    def test_bad_samples_rejected(self):
        for key, bad in (('ticks',[0]*4),('goal',[True]*5),('voltage',[float('nan')]*5),
                         ('t',self.rows[0]['t']),('ticks',[5000]*5)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.doc = json.loads(self.raw)
                self.doc['samples'][1][key] = bad
                self.check_doc()

    def test_power_and_servo_discontinuities(self):
        for key,bad,issue in [('voltage',10.8,'supply'),('errors',2,'servo_state'),
                              ('current',-161,'overcurrent'),('enabled',0,'servo_state')]:
            self.doc = json.loads(self.raw)
            self.doc['samples'][21][key][2] = bad
            with self.subTest(key=key):
                trace = self.check_doc()
                self.assertIn(issue,trace['issues'])
                self.assertEqual(trace['segments'][1]['kind'], 'after_gap')
                self.assertEqual(trace['step_count'], 7)
                self.assertEqual(trace['observed_ranges'][0]['last_index'],20)

    def test_sampling_gap_breaks_span(self):
        for row in self.rows[22:]:
            row['t'] += .6
        result = self.check_doc()
        self.assertEqual(result['gaps'][0]['reasons'], ['sample_gap'])
        self.assertEqual(result['segments'][1]['kind'], 'after_gap')
        self.assertEqual(result['step_count'],7)

    def test_separate_goal_changes_and_stability(self):
        self.rows[22]['goal'][1] += 2
        self.rows[42]['ticks'][0] += 10
        self.rows[-2]['ticks'][1] += 6
        result = self.check_doc()
        self.assertIn('multiple_goal_changes',result['issues'])
        self.assertIn('multiple_axes',result['issues'])
        self.assertIn('unstable_endpoint',result['issues'])
        self.assertFalse(result['end_stable'])

    def test_sessions_do_not_bridge(self):
        self.doc['power_session_id'] = 'a'
        self.doc['finished_utc'] = '2026-12-12T09:06:00.000000+00:00'
        first = self.write_fixture('first.json')
        self.doc['finished_utc'] = '2026-12-12T09:06:30.000000+00:00'
        second = self.write_fixture('second.json')
        self.doc['finished_utc'] = '2026-12-12T09:06:45.000000+00:00'
        self.doc['power_session_id'] = 'b'
        third = self.write_fixture('third.json')
        report = h.review(self.config,[self.trace,third,first,second])
        self.assertEqual(report['traces'][-1]['sha256'], DIGEST)
        boundaries = report['file_boundaries']
        self.assertEqual([b['power_relation'] for b in boundaries],
                         ['same_declared_session','different_declared_session','unknown'])
        self.assertEqual(boundaries[1]['reason'], 'possible_time_overlap')
        self.assertTrue(all(not b['continuity_proven'] for b in boundaries))

    def test_cli_and_output_protection(self):
        out = self.folder/'report.json'
        args = ['--config',str(self.config),'--trace',str(self.trace),'--trace',str(self.trace),
                '--output',str(out)]
        console = io.StringIO()
        with redirect_stdout(console):
            self.assertEqual(h.main(args),0)
            self.assertEqual(h.main(args),0)
        report = json.loads(out.read_bytes())
        self.assertIn(report['summary_zh'],console.getvalue())
        self.assertEqual(report['duplicate_count'],1)
        for name in ('arm_config.json','arm_trace_original.json','arm_planning_calibration.json',
                     'ordinary.json','output.py'):
            dest = self.folder/name
            dest.write_bytes(b'{}')
            with self.subTest(name=name), redirect_stderr(io.StringIO()):
                self.assertEqual(h.main(args[:-1]+[str(dest)]),2)
                self.assertEqual(dest.read_bytes(),b'{}')
        with self.assertRaises(ValueError):
            h.write_report(out,report,[out])


if __name__ == '__main__':
    unittest.main()
