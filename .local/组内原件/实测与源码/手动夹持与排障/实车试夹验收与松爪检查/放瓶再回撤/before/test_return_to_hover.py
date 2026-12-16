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
        with patch.dict(sys.modules,{'arm_control':Mock(),'fcntl':Mock(),'bottle_pick':p}):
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

    def tearDown(self):
        if self._testMethodName!='test_retract':
            self.assertEqual(self.t.bus.writes,[])

    def test_retract(self):
        self.task.retreat(True)
        self.assertEqual(self.t.goals(),[(14,v) for v in [1779,1753,1728,1702,1676,1651]])
        self.assertEqual(self.t.p.fresh_answer.call_args.args[0],'CLEAR')

    def test_precheck(self):
        self.task.retreat(False)
        self.t.p.fresh_answer.assert_not_called()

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
