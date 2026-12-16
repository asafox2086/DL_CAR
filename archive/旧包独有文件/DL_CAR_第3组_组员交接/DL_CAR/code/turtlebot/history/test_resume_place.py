import sys
sys.path.insert(0,sys.argv[3])
import json,sys
from pathlib import Path
from unittest.mock import Mock,patch
from types import SimpleNamespace as NS
import importlib.util
from test_bottle_teach import BottleTeach
record=json.loads(Path(sys.argv[1]).read_bytes())
for choices, expected in [([False],0),([True,False],1),([True,True],7)]:
 t=BottleTeach()
 t.setUp()
 p=t.p
 spec=importlib.util.spec_from_file_location('held',sys.argv[2])
 h=importlib.util.module_from_spec(spec)
 with patch.dict(sys.modules,{'arm_control':Mock(ROOT=p.ROOT),'bottle_pick':p,'fcntl':Mock()}):
  spec.loader.exec_module(h)
 h.time=p.time
 h.identity=Mock()
 p.TrialStation=Mock
 t.station=Mock()
 p.read_record=Mock(return_value=record)
 p.binding_for=Mock()
 p.boot_id=Mock(return_value=record['boot_id'])
 p.arm_bounds=Mock(return_value={i:(0,9000) for i in range(11,16)})
 p.live_console.return_value=True
 p.fresh_answer=Mock(side_effect=choices)
 p.observe.side_effect=[record['target']]*3
 b=t.bus
 b.pos=dict(zip(p.IDS,(2308,2201,2101,1814,5714)))
 b.operating_modes={15:5}
 oldread=b.read
 b.read=lambda i,a,w:6297 if a==140 else 0 if a==122 else oldread(i,a,w)
 orig=b.sample
 def read(require_torque=False):
  state=orig(require_torque)
  for m in state.values():m['error']=0
  for k,v in {11:2307,12:2186,13:2093}.items():state[k]['goal']=v
  if b.pos[15]==5714:state[15].update(goal=6297,current_ticks=65)
  if b.pos[14]==1814:state[14]['goal']=1812
  return state
 b.sample=read
 task=h.prepare(b,t.station)
 assert not b.writes
 task.contact.return_session=t.station
 task.run()
 goals=t.goals()
 assert len(goals)==expected and all(i==14 or (i==15 and v==5213) for i,v in goals),goals
 if expected==7:assert goals[-1]==(14,1651)
 print(choices,goals)
 t.doCleanups()
