"""Dry checks for the actual keyboard logic. No hardware imports or I/O."""
import ast
from pathlib import Path
import unittest
from types import SimpleNamespace

class Clock:
    def __init__(self):
        self.t=1.
    def sleep(self,t):
        self.t+=t
        if self.t>10: raise AssertionError('stalled')
    def monotonic(self):return self.t

class FakeArm:
    def __init__(self):
        self.calls=[]
        self.drive_modes={i:4 for i in range(11,16)}
        self.pos={i:2000 for i in self.drive_modes}
        self.frozen=False
    def read(self,i,a,w):
        if a==132:return self.pos[i]
        return {48:4095,52:0,64:1,70:0,108:180,112:700}[a]
    def sample(self,require_torque=False):
        return {i:dict(goal=p,pos=p,current_ticks=0,torque=1) for i,p in self.pos.items()}
    def write(self,i,a,w,v):
        self.calls.append((i,a,v))
        if a==116 and not self.frozen:self.pos[i]=v

class Wide(unittest.TestCase):
    def setUp(self):
        self.arm=FakeArm()
        self.clock=Clock()
        self.inputs=[]
        self.log=[]
        self.station=SimpleNamespace(verify=lambda:None)
        keys={str((j*2+k+1)%10):(11+j,1 if not k else -1) for j in range(5) for k in range(2)}
        self.ns=dict(time=self.clock,KEYS=keys,IDS=range(11,16),
            select=SimpleNamespace(select=lambda *a:(bool(self.inputs),None,None)),
            os=SimpleNamespace(read=lambda *a:self.inputs.pop(0)),
            sys=SimpleNamespace(stdin=SimpleNamespace(fileno=lambda:0)),
            emit=lambda msg,**kw:self.log.append((msg,kw)))
        p=Path(__file__).parent/'robot'/'arm_control.py'
        module=ast.parse(p.read_bytes(),str(p))
        module.body=[f for f in module.body if getattr(f,'name',None) in {'Keys','jog_target','manual_jog','hold'}]
        exec(compile(module,str(p),'exec'),self.ns)
    def test_disconnect(self):
        k=self.ns['Keys'](True)
        self.inputs=[b'6',b'666',b'6',b's',b'6',b'']
        self.assertEqual(k.read(),'6')
        self.clock.sleep(.25)
        self.assertIsNone(k.read())
        self.assertIsNone(k.read())
        self.assertIsNone(k.read())
        self.assertEqual(k.read(),'6')
        self.assertIsNone(k.read())
        self.assertTrue(k.closed)
    def test_quit(self):
        k=self.ns['Keys'](True)
        self.inputs=[b'6q6']
        self.assertIsNone(k.read())
        self.assertTrue(k.closed)
    def test_all_keys(self):
        for key,(i,d) in self.ns['KEYS'].items():
            with self.subTest(key=key):
                self.arm=FakeArm();self.log=[];self.clock.t=1.
                self.inputs=[key.encode()]*11+[b's']*8+[b'q']
                self.ns['manual_jog'](self.arm,self.station)
                self.assertGreater(d*(self.arm.pos[i]-2000),0)
                self.assertTrue(all(p==2000 for j,p in self.arm.pos.items() if j!=i))
                held=[kw for msg,kw in self.log if '松键反馈' in msg]
                self.assertEqual(len(held),1)
                self.assertEqual(held[0]['hold_error'],0)
                self.assertEqual(held[0]['id'],i)
                self.assertEqual(self.arm.calls[-1],(15,112,700))
    def test_do_not_repeat_stall(self):
        self.arm.frozen=True
        self.inputs=[b'6']*60+[b's']*10+[b'q']
        self.ns['manual_jog'](self.arm,self.station)
        self.assertEqual([v for i,a,v in self.arm.calls if a==116],[1964,2000])
        self.assertTrue(any('跟随不足' in msg for msg,x in self.log))
    def test_stale_input_keeps_still(self):
        self.inputs=[b'6',b'6',b'6',b's',b'q']
        count=[0]
        def verify():
            count[0]+=1
            if count[0]==2:self.clock.sleep(.5)
        self.station.verify=verify
        self.ns['manual_jog'](self.arm,self.station)
        self.assertEqual(len([a for _,a,_ in self.arm.calls if a==116]),2)
    def test_intermittent_load(self):
        self.inputs=[b'6']*4
        def verify():
            if self.arm.pos[13]!=2000:raise RuntimeError('station guard')
        self.station.verify=verify
        with self.assertRaisesRegex(RuntimeError,'station guard'):
            self.ns['manual_jog'](self.arm,self.station)
        self.assertEqual(self.arm.calls[-1],(15,112,700))
    def test_observer(self):
        import base_battery_observer as b
        compile(b.PROBE,'observer','exec')
        for pct in (14,21,25,95):
            msg=b.format_reading(dict(percent=pct,voltage=14.5,docked=True,status=0))
            self.assertIn('在座',msg)
            self.assertEqual(pct<25,'低电提醒' in msg)
        with self.assertRaises(ValueError):
            b.format_reading(dict(percent=float('nan'),voltage=0))
if __name__=='__main__':unittest.main()
