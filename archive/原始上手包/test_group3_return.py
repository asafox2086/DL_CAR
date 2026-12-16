"""Entirely local checks of the constrained return and its status display."""
import ast
import importlib.util
from pathlib import Path
import json
import unittest
from types import SimpleNamespace
import io
import contextlib
import test_jog_safety as dry

HERE=Path(__file__).resolve().parent
SPEC=importlib.util.spec_from_file_location('inventory',HERE/'robot/group3_ready.py')
g=importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(g)


def config():
    return dict(mac=g.MAC,serial=g.SERIAL,
        home={str(i):p for i,p in enumerate([2025,1970,1991,2060,-211],11)},
        limits={str(i):[p-28,p+28] for i,p in enumerate([2025,1970,1991,2060,-211],11)})


class TestGuide(unittest.TestCase):
    def setUp(self):
        self.cfg=config()
        self.limit=g.make_limiter(self.cfg)

    def test_single_step(self):
        for i in range(11,15):
            target=self.cfg['home'][str(i)]
            for pos in range(8,4088,5):
                for sign in (1,-1):
                    req=max(8,min(4087,pos+44*sign))
                    value,_=self.limit(i,pos,req)
                    if (req-pos)*(target-pos)<=0 or abs(target-pos)<=3:
                        self.assertIsNone(value)
                    else:
                        self.assertTrue(0<(value-pos)*sign<=24)
                        self.assertLessEqual(abs(value-pos),abs(req-pos))
                        self.assertTrue((value-target)*(pos-target)>=0)

    def test_binding(self):
        with self.assertRaises(ValueError):
            g.make_limiter({**self.cfg,'serial':'00000000'})

    def test_dock_transition(self):
        spec=importlib.util.spec_from_file_location('watch',HERE/'robot/undock_observe.py')
        mod=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        gate=mod.Gate()
        for i,(docked,expected) in enumerate([(True,False),(False,False),(True,False),
                (False,False),(False,True),(True,False)]):
            gate.update(i,docked)
            self.assertEqual(gate.ready(i),expected)
        gate.update(7,False)
        gate.update(15,False)
        self.assertFalse(gate.ready(15))
        gate.update(16,False)
        self.assertTrue(gate.ready(16))
        self.assertFalse(gate.ready(19.1))

    def test_observer_no_actuator_path(self):
        src=HERE/'robot/undock_observe.py'
        node=ast.parse(src.read_bytes(),str(src))
        forbidden={'Arm','create_publisher','create_client','write_goal','Popen','manual_jog','hold','move'}
        self.assertFalse([f for f in ast.walk(node) if isinstance(f,ast.Call)
            and getattr(f.func,'attr',getattr(f.func,'id','')) in forbidden])

    def test_raw_signed(self):
        for p in (-211,0,4030):
            for req in (p+24,p-24):
                self.assertIsNone(self.limit(15,p,req)[0])

    def test_raw_sample(self):
        rows=[{i:dict(pos=x,goal=x,torque=1,error=0,voltage=12.1)
           for i,x in enumerate([2000,2000,2000,2000,4030],11)} for _ in range(8)]
        def report():return g.summarize_arm(self.cfg,rows)
        self.assertTrue(report()['jaw_reference_gap'])
        self.assertIsNone(report()['axes'][-1]['remaining_deg'])
        self.assertFalse(report()['recorded_window'])
        rows[0][15]['voltage']=10.8
        self.assertFalse(report()['jog_sample_ok'])
        rows[-1][12]['pos']+=9
        self.assertFalse(report()['settled'])

    def run_key(self,key):
        t=dry.Wide()
        t.setUp()
        t.inputs=[key.encode()]*32+[b's']*6+[b'q']
        t.ns['manual_jog'](t.arm,t.station,return_limiter=self.limit)
        return [(i,v) for i,a,v in t.arm.calls if a==116]

    def test_real_loop(self):
        for key in '23580':
            self.assertEqual(self.run_key(key),[])
        for key,i in [('1',11),('4',12),('6',13),('7',14)]:
            writes=self.run_key(key)
            self.assertTrue(writes)
            self.assertTrue(all(axis==i for axis,_ in writes))
            self.assertLessEqual(abs(writes[-1][-1]-self.cfg['home'][str(i)]),3)

    def test_station(self):
        src=HERE/'robot/arm_control.py'
        parent=type('Base',(),dict(verify=lambda self:None))
        node=ast.parse(src.read_bytes(),str(src))
        node.body=[x for x in node.body if getattr(x,'name','')=='Station']
        ns=dict(Base=parent,time=SimpleNamespace(monotonic=lambda:10),rclpy=SimpleNamespace(spin_once=lambda *a,**kw:None))
        exec(compile(node,str(src),'exec'),ns)
        s=ns['Station']()
        s.node=None
        for dock,events in [((8,False),(10,True)),((8,True),(10,False)),((6,True),(10,True)),((10,True),(8,True))]:
            s.motion_gates={'dock':dock,'hazards':events}
            with self.assertRaises(RuntimeError):
                s.verify()
        s.motion_gates={'dock':(10,True),'hazards':(10,True)}
        s.verify()

    def test_display(self):
        from arm_angle_review import AngleDisplay
        d=AngleDisplay()
        axes=[dict(id=i,actual=2000,home=2020) for i in range(11,15)]
        with contextlib.redirect_stdout(io.StringIO()) as f:
            d.observe('【起点】'+json.dumps(dict(axes=axes)))
            d.observe('【连续移动】'+json.dumps(dict(id=13,position=2010)))
        self.assertIn('距原位 +0.88°',f.getvalue())


if __name__=='__main__':
    unittest.main()
