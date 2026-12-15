import json
from pathlib import Path
import tempfile,unittest,io
from contextlib import redirect_stdout
from unittest.mock import patch
import arm_angle_review as a

def row(t,val,jaw=4030):
 return dict(t=t/10,ticks=[2980,2064,val,2646,jaw],enabled=[1]*5,errors=[0]*5,voltage=[12.3]*5)

def series(ticks,reverse=False,sign=-1):
 values=list(range(0,ticks,30))+[ticks]
 if reverse:values=values+[ticks]*6+values[::-1]
 values=[0]*6+values+[values[-1]]*6
 return [row(i,2297+sign*x) for i,x in enumerate(values)]

class Tests(unittest.TestCase):
 def test_phase_errors(self):
  rows=[]
  for g,positions in [(2281,[2282,2283,2283]),(2276,[2278,2279,2278]),(2279,[2280,2281,2280])]:
   for p in positions:
    r=row(len(rows),p)
    r['goal']=[2982,2063,g,2646,4030]
    rows.append(r)
  result=a.phase_errors(rows,13,2276)
  self.assertEqual(result['move']['error_ticks'],2)
  self.assertEqual(result['hold']['error_ticks'],1)
  rows[-1]['ticks'][2]=2283
  self.assertFalse(a.phase_errors(rows,13,2276)['hold']['within_three_ticks'])
  with self.assertRaises(ValueError):a.phase_errors(rows[:-3],13,2276)
 def test_measured_15(self):
  for sign in (1,-1):
   self.assertFalse(a.sweep(series(170,True,sign))[2]['at_least_15'])
   self.assertTrue(a.sweep(series(171,False,sign))[2]['at_least_15'])
   self.assertFalse(a.sweep(series(171,False,sign))[2]['at_least_30'])
 def test_small_return_trips(self):
  rows=series(100,True)
  self.assertFalse(a.sweep(rows)[2]['at_least_15'])
 def test_under(self):
  self.assertFalse(a.sweep(series(341))[2]['at_least_30'])
 def test_over(self):
  self.assertTrue(a.sweep(series(342))[2]['at_least_30'])
 def test_reverse(self):
  self.assertTrue(a.sweep(series(342,True))[2]['at_least_30'])
 def test_positive(self):
  self.assertEqual(a.sweep(series(342,sign=1))[2]['degrees'],30.0586)
 def test_not_path_length(self):
  self.assertFalse(a.sweep(series(200,True))[2]['at_least_30'])
 def test_jaw(self):
  rows=[row(i,2297,4030-i*15) for i in range(50)]
  self.assertEqual(len(a.sweep(rows)),4)
  self.assertFalse(any(r['at_least_30'] for r in a.sweep(rows)))
 def test_power_jump_time(self):
  for field,val in [('voltage',[10.5]*5),('enabled',[0]*5),('errors',[2]*5),('t',-1),('ticks',[0]*5)]:
   rows=series(342)
   rows[6][field]=val
   with self.assertRaises(ValueError):a.sweep(rows)
 def test_reject_unknown(self):
  with self.assertRaises(ValueError):a.fetch('other_trace.json; ls')
 def test_display(self):
  with redirect_stdout(io.StringIO()) as f:
   ui=a.AngleDisplay()
   ui.observe('【起点】实测与登记范围 {"axes":[{"id":13,"actual":2297}]}')
   ui.observe('【连续移动】 {"id":13,"start":2250,"position":1955,"target":1950}')
   ui.observe('【连续移动】 {"id":15,"position":2000}')
   ui.observe('【连续移动】 {bad}')
   ui.observe('【路径观测】 {"file":"arm_trace_20261212T081547784570Z.json"}')
   self.assertTrue(ui.trace)
   self.assertIn('-30.06°',f.getvalue())
   self.assertNotIn('15 号',f.getvalue())
 def test_output(self):
  rows=series(342)
  data=dict(schema=1,mac=a.MAC,serial=a.SERIAL,samples=rows,
            operating_modes={'11':3,'12':3,'13':3,'14':3,'15':5},
            summary={'count':len(rows),'review':['outside_recorded_home']})
  ui=a.AngleDisplay()
  ui.trace='arm_trace_20261212T081547784570Z.json'
  with tempfile.TemporaryDirectory() as d,patch.object(a,'__file__',str(Path(d)/'test.py')),patch.object(a,'fetch',return_value=json.dumps(data).encode()),redirect_stdout(io.StringIO()):
   ui.finish()
   out=json.loads(next(Path(d).rglob('*.angles.json')).read_bytes())
   self.assertTrue(out['axes'][2]['at_least_30'])
  data['mac']='wrong'
  with self.assertRaises(ValueError):a.evaluate(data)
if __name__=='__main__':
 unittest.main()
