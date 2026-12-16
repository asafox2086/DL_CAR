"""Hardware-free regression for the Group 3 capture module."""
from pathlib import Path
import copy, json, sys, tempfile, unittest
here=Path(__file__).resolve().parent
robot=here.parents[1]/"turtlebot"/"robot"
sys.path.insert(0,str(robot))
import arm_route_capture as a

raw=(here/'inputs/reference.json').read_bytes()
cfg=json.loads(raw)
p0=list(cfg['home'].values())
def fixture(values):
    return {i:dict(pos=v,goal=v,current_ticks=0,voltage=12.1,torque=1,error=0) for i,v in zip(a.IDS,values)}
def seq(delta=8):
    return [a.pack(fixture([p0[0]+(delta if j<6 else 0)]+p0[1:]), j*.1) for j in range(12)]
def report(rows):
    return a.summarize(rows,cfg,'completed')

class Checks(unittest.TestCase):
    def test_real_config(self):
        self.assertEqual(a.digest(raw),'8d266610b3ab9b6b1852e102a44ac7905feb03a36e46675edffea66b303901bb')
        self.assertTrue(all(s['in_range'] for s in a.compare(cfg,p0)))
    def test_actual_ArmHome_input(self):
        recorded=next(line for line in (here/'inputs/actual_home.txt').read_text(encoding='utf8').splitlines() if '"motors"' in line)
        d=json.loads(recorded[recorded.index('{'):])['motors']
        data=[a.pack({int(i):m for i,m in d.items()},j*.1) for j in range(10)]
        self.assertEqual(report(data)['review'],['outside_recorded_home','stationary'])
        self.assertEqual(report(data)['end_check'][4]['actual'],4050)
    def test_valid_observation(self):
        summary=report(seq())
        self.assertEqual(summary['review'],[])
        self.assertEqual(summary['changes'][0]['changed_ids'],[11])
        self.assertEqual(summary['usage'],'observation_only')
        self.assertNotIn('recovery',summary)
    def test_multi(self):
        x=seq()
        x[6]['ticks'][3]+=6
        self.assertIn('multiple_axes',report(x)['review'])
    def test_signed(self):
        x=seq()
        for r in x[6:]:r['ticks'][4]+=4096
        summary=report(x)
        self.assertIn('sample_jump',summary['review'])
        self.assertFalse(summary['end_check'][4]['in_range'])
    def test_gap(self):
        x=seq()
        x[7]['t']+=1
        self.assertIn('sample_gap',report(x)['review'])
    def test_failing_voltage(self):
        x=seq()
        x[1]['voltage'][2]=10.7
        self.assertIn('supply',report(x)['review'])
    def test_torque_changes(self):
        x=seq()
        x[8]['enabled'][3]=0
        self.assertIn('servo_state',report(x)['review'])
    def test_status(self):
        self.assertIn('interrupted',a.summarize(seq(),cfg,'interrupted')['review'])
    def test_drift(self):
        x=seq()
        x[-1]['ticks'][1]+=3
        self.assertIn('unstable_endpoint',report(x)['review'])
    def test_passive(self):
        class Fake:
            def sample(self,*args,**kwargs):return fixture(p0)
            def write(self,*args,**kwargs):raise AssertionError('unexpected I/O')
        rec=a.Recorder()
        bus=a.ObservedBus(Fake(),rec)
        for _ in range(8): bus.sample()
        with tempfile.TemporaryDirectory() as d:
            path,r=rec.save(Path(d),raw,{},'snapshot')
            self.assertIn('snapshot',r['review'])
            self.assertEqual(json.loads(path.read_bytes())['samples'][0]['ticks'],p0)
    def test_empty(self):
        with self.assertRaises(ValueError):report([])
if __name__=='__main__':unittest.main(verbosity=2)
