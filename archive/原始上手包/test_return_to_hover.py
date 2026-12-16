import unittest
import importlib
import sys
from unittest.mock import Mock, patch
import test_bottle_teach as teaching


class ReturnToHover(unittest.TestCase):
    def setUp(self):
        t=teaching.BottleTeach()
        t.setUp()
        self.addCleanup(t.doCleanups)
        self.t=t
        p=t.p
        with patch.dict(sys.modules,{'arm_control':Mock(ROOT=p.ROOT,Station=object),'fcntl':Mock(),'bottle_pick':p}):
            h=importlib.import_module('return_to_hover')
        h.time=p.time
        p.TrialStation=Mock
        p.live_console.return_value=True
        p.fresh_answer=Mock(return_value=True)
        target=dict(teaching.TARGET,method='aligned_depth',frames=3)
        p.observe.return_value=target
        wrist=[1651,1676,1702,1728,1753,1779,1812]
        path=[(2306,2200,2100,v,5217) for v in wrist]
        plan=(path,[(14,v) for v in wrist[1:]],5213,6297,1)
        t.bus.pos=dict(zip(p.IDS,(2308,2198,2100,1814,5213)))
        self.task=h.EmptyReturn(t.bus,t.station,{'target':target},plan)
        self.h=h
        self.plan=plan
        self.record={'target':target}

    def tearDown(self):
        if self._testMethodName not in ('test_retract','test_after_interrupted_release'):
            self.assertEqual(self.t.bus.writes,[])

    def test_retract(self):
        self.task.retreat(True)
        self.assertEqual(self.t.goals(),[(14,v) for v in [1779,1753,1728,1702,1676,1651]])
        self.assertEqual(self.t.p.fresh_answer.call_args.args[0],'CLEAR')

    def test_precheck(self):
        self.task.retreat(False)
        self.t.p.fresh_answer.assert_not_called()

    def interrupted(self):
        h=self.h.SupportedRelease
        h.marker.write_text('1797321726140824124')
        t=self.t
        t.p.boot_id.return_value=h.session
        t.bus.pos[15]=5214
        rd=t.bus.read
        t.bus.read=lambda i,a,w:t.bus.pos[15] if a==140 else rd(i,a,w)

    def test_after_interrupted_release(self):
        self.interrupted()
        self.task.retreat(True)
        self.assertEqual(self.t.goals(),[(15,5213)]+[(14,v) for v in (1779,1753,1728,1702,1676,1651)])
        self.assertEqual([x.args[0] for x in self.t.p.fresh_answer.call_args_list],['CLEAR'])

    def test_after_interrupted_probe(self):
        self.interrupted()
        self.task.retreat(False)
        self.t.p.fresh_answer.assert_not_called()

    def test_after_interrupted_cancel(self):
        self.interrupted()
        self.t.p.fresh_answer.return_value=False
        self.task.retreat(True)

    def test_after_interrupted_bad_marker(self):
        self.interrupted()
        self.h.SupportedRelease.marker.write_text('other')
        with self.assertRaises(RuntimeError): self.task.retreat(True)

    def test_after_interrupted_trajectory(self):
        self.interrupted()
        self.t.bus.read=lambda i,a,w:6297 if a==140 else 65
        with self.assertRaises(RuntimeError): self.task.retreat(True)

    def test_after_interrupted_contact(self):
        self.interrupted()
        state=self.t.bus.sample()
        state[15]['current_ticks']=5
        self.t.bus.sample=Mock(return_value=state)
        with self.assertRaises(RuntimeError): self.task.retreat(True)

    def test_interrupted_different_boot(self):
        self.interrupted()
        self.t.p.boot_id.return_value='different'
        with self.assertRaises(RuntimeError): self.task.retreat(True)

    def test_still_holding(self):
        self.t.bus.pos[15]=5731
        with self.assertRaisesRegex(RuntimeError,'夹爪仍受力'):
            self.task.retreat(True)

    def test_loaded_open(self):
        sample=self.t.bus.sample()
        sample[15]['current_ticks']=65
        self.t.bus.sample=Mock(return_value=sample)
        with self.assertRaisesRegex(RuntimeError,'夹爪仍受力'):
            self.task.retreat(True)

    def test_cancel(self):
        self.t.p.fresh_answer.return_value=False
        self.task.retreat(True)

    def test_wrong_pose(self):
        self.t.bus.pos[14]=1651
        with self.assertRaises(RuntimeError):self.task.retreat(True)

    def test_bottle_shift_after_clear(self):
        ok=self.t.p.observe.return_value
        self.t.p.observe.side_effect=[ok,dict(ok,x=.54)]
        with self.assertRaises(RuntimeError):self.task.retreat(True)

    def test_docked(self):
        self.t.station.verify.side_effect=RuntimeError('底盘仍在座')
        with self.assertRaisesRegex(RuntimeError,'在座'):self.task.retreat(True)

    def test_missing_depth(self):
        self.t.p.observe.side_effect=self.t.p.DepthUnavailable('深度缺失')
        with self.assertRaises(self.t.p.DepthUnavailable):self.task.retreat(True)


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        self.base=ReturnToHover()
        self.base.setUp()
        self.addCleanup(self.base.doCleanups)
        t=self.base.t
        self.t=t
        self.cls=self.base.h.SupportedRelease
        self.cls.marker=t.p.ROOT/'once'
        self.cls.previous=t.p.ROOT/'previous'
        t.p.boot_id.return_value=self.cls.session
        bus=t.bus
        bus.pos[15]=5731
        bus.operating_modes={15:5}
        read=bus.read
        bus.read=lambda i,a,w:6297 if a==140 else read(i,a,w)
        sample=bus.sample
        def snapshot(require_torque=False):
            st=sample(require_torque)
            for i,v in [(11,2307),(12,2186),(13,2093)]:
                st[i]['goal']=v
            if bus.pos[14]==1814:st[14]['goal']=1812
            if bus.pos[15]!=5213:st[15].update(goal=6297,current_ticks=65)
            return st
        bus.sample=snapshot

    def run_cycle(self,operator=True):
        t=self.t
        args=t.bus,t.station,self.base.record,self.base.plan
        if self.cls.qualify(*args).release(operator):
            self.base.h.EmptyReturn(*args).retreat(operator)

    def test_both(self):
        self.run_cycle()
        self.assertEqual(self.t.goals(),[(15,5213)]+[(14,v) for v in (1779,1753,1728,1702,1676,1651)])
        self.assertEqual([k.args[0] for k in self.t.p.fresh_answer.call_args_list],['SUPPORTED','CLEAR'])

    def test_only_release(self):
        self.t.p.fresh_answer.side_effect=[True,False]
        self.run_cycle()
        self.assertEqual(self.t.goals(),[(15,5213)])

    def test_cancel(self):
        self.t.p.fresh_answer.return_value=False
        self.run_cycle()
        self.assertFalse(self.cls.marker.exists())
        self.assertFalse(self.t.bus.writes)

    def test_probe(self):
        self.run_cycle(False)
        self.assertFalse(self.t.bus.writes)
        self.t.p.fresh_answer.assert_not_called()

    def reject(self):
        with self.assertRaises(RuntimeError):self.run_cycle()
        self.assertFalse(self.t.bus.writes)

    def test_repeat(self):
        self.cls.marker.touch()
        self.reject()

    def test_other_boot(self):
        self.t.p.boot_id.return_value='other'
        self.reject()

    def test_pose(self):
        self.t.bus.pos[14]=1651
        self.reject()

    def test_other_grip(self):
        self.t.bus.pos[15]=5690
        self.reject()

    def test_dock(self):
        self.t.station.verify.side_effect=RuntimeError('dock')
        self.reject()

    def test_wrong_depth(self):
        self.t.p.observe.return_value=dict(self.t.p.observe.return_value,x=.5)
        self.reject()

    def test_after_support(self):
        ok=self.t.p.observe.return_value
        self.t.p.observe.side_effect=[ok,dict(ok,x=.5)]
        self.reject()

    def setup_trial(self):
        self.cls.marker.write_text('1797321726140824124')
        self.cls=self.base.h.TrialRelease
        self.t.bus.pos[15]=5722
        self.t.p.time.time_ns=lambda:self.cls.source_stamp+10**9
        self.t.p.observe.return_value.update(x=.32094,y=.03365,z=.11576,
                                             stamp_ns=self.cls.source_stamp+1)

    def test_later_trial(self):
        self.setup_trial()
        self.run_cycle()
        self.assertEqual(self.t.goals(),[(15,5213)]+[(14,v) for v in (1779,1753,1728,1702,1676,1651)])
        self.assertEqual(self.base.h.SupportedRelease.marker.read_text(),'1797321726140824124')
        self.assertTrue(self.cls.marker.is_file())

    def test_later_repeat(self):
        self.setup_trial()
        self.cls.marker.touch()
        self.reject()

    def test_later_wrong_grip(self):
        self.setup_trial()
        self.t.bus.pos[15]=5731
        self.reject()

    def test_later_stale_depth(self):
        self.setup_trial()
        self.t.p.observe.return_value['stamp_ns']=self.cls.source_stamp
        self.reject()

    def test_later_expiry(self):
        self.setup_trial()
        self.t.p.time.time_ns=lambda:self.cls.source_stamp+3600*10**9
        self.reject()

    def test_later_cancel(self):
        self.setup_trial()
        self.t.p.fresh_answer.return_value=False
        self.run_cycle()
        self.assertFalse(self.t.bus.writes)
        self.assertFalse(self.cls.marker.exists())
