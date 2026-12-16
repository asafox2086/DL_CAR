import numpy as np,sys,json,math,ast
from pathlib import Path
local=Path(__file__).resolve().parent
robot=local.parents[1]/"turtlebot"/"robot"
sys.path.insert(0,str(robot))
out=local/"results"
out.mkdir(exist_ok=True)
from mission_plan import Grid,rectangle
from patrol_region import connected_path
from mission_plan import BODY_CLEARANCE,world_to_local
p=local/(sys.argv[1] if len(sys.argv)>1 else 'live_grid_06')
data=json.loads((p/'samples.json').read_bytes())
recs=[]
for i,s in enumerate(data):
 cells=np.load(p/('grid%d.npz'%i))['cells']
 pose=s['pose']
 g=Grid(cells,s['meta'],s['area'])
 r,c=g.cell(pose)
 res=g.meta['res']
 y,x=np.ogrid[:cells.shape[0],:cells.shape[1]]
 zone=np.hypot(y-r,x-c)*res<=BODY_CLEARANCE
 unknown=zone&(cells<0)
 offsets=[world_to_local(pose,g.center(cell)) for cell in np.argwhere(unknown)]
 poss=[(math.dist(pose[:2],g.center(rc)),g.center(rc)) for rc in np.argwhere(g.floor)]
 nearest=min(poss) if poss else (None,None)
 assert s['safe']==g.safe(pose) and unknown.sum()==s['unknown']
 recs.append(dict(frame=i+1,safe=s['safe'],known_free=s['free'],unknown=s['unknown'],occupied=s['occupied'],unknown_xy_in_base=offsets,nearest_clear_cell_distance_m=nearest[0]))
print([(q['unknown'],q['occupied'],q['safe']) for q in recs])
print('closest eligible centre',nearest)
print('unknown centres cm (fwd,left)',np.rint(100*np.asarray(offsets)).tolist())
print('delta t',(data[-1]['stamp_ns']-data[0]['stamp_ns'])/1e9)
print('cell',r,c,'pose',pose,'num adjacent',g.floor.sum())
(out/(p.name+'-checks.json')).write_text(json.dumps(recs,indent=2,default=float))
