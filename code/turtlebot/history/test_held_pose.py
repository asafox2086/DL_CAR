import sys
sys.path.insert(0,sys.argv[3])
import json,sys
from pathlib import Path
from unittest.mock import Mock,patch
from types import SimpleNamespace as NS
import importlib.util
from test_bottle_teach import BottleTeach
record=json.loads(Path(sys.argv[1]).read_bytes())
for choices, expected in [([False],0),([True,False],6),([True,True,False],7),([True]*3,13)]:
 t=BottleTeach()
 t.setUp()
 p=t.p
 spec=importlib.util.spec_from_file_location('held',sys.argv[2])
 h=importlib.util.module_from_spec(spec)
 with patch.dict(sys.modules,{'arm_control':Mock(ROOT=p.ROOT),'bottle_pick':p,'fcntl':Mock()}):
  spec.loader.exec_module(h)
 h.time=p.time
 h.check_files=Mock()
 p.read_record=Mock(return_value=record)
 p.binding_for=Mock()
 p.boot_id=Mock(return_value=record['boot_id'])
 p.arm_bounds=Mock(return_value={i:(0,9000) for i in range(11,16)})
 p.live_console.return_value=True
 p.fresh_answer=Mock(side_effect=choices)
 # Newer PlaceBack rechecks the origin at the support prompt.
 p.observe.side_effect=[dict(record['target'],**h.HIGH)] + [record['target']]*3
 b=t.bus
 b.pos=dict(zip(p.IDS,(2308,2196,2101,1651,5676)))
 orig=b.sample
 def read(require_torque=False):
  state=orig(require_torque)
  for m in state.values():m['error']=0
  for k,v in {11:2307,12:2186,13:2093}.items():state[k]['goal']=v
  if b.pos[15]==5676:state[15].update(goal=6297,current_ticks=65)
  return state
 b.sample=read
 real=read()
 real[14]['pos']=1655
 h.grip(real,(2306,2200,2100,1651,5217))
 for axis,field,value in [(12,'goal',2200),(13,'goal',2100),(12,'pos',2191),(12,'pos',2203),(14,'goal',1656),(15,'pos',5690)]:
  bad=read()
  bad[axis][field]=value
  try:h.grip(bad,(2306,2200,2100,1651,5217))
  except RuntimeError:pass
  else:raise AssertionError((axis,field,value))
 task=h.prepare(b,t.station)
 assert not b.writes
 task.contact.return_session=t.station
 task.run()
 goals=t.goals()
 assert len(goals)==expected and all(i==14 or (i==15 and v==5213) for i,v in goals),goals
 if expected==13:assert goals[-1]==(14,1651)
 try:task.run()
 except RuntimeError:pass
 else:raise AssertionError('repeat')
 print(choices,goals)
 t.doCleanups()
