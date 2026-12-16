import numpy as np,sys,json,math,ast
from pathlib import Path
from PIL import Image
local=Path(__file__).resolve().parent
robot=local.parents[1]/"turtlebot"/"robot"
sys.path.insert(0,str(robot))
out=local/"results"
out.mkdir(exist_ok=True)
from mission_plan import Grid,rectangle
from patrol_region import connected_path
p=local.parents[2]/'data/maps/20261212_144254'
cfg=dict(s.split(': ',1) for s in (p/'map.yaml').read_text().splitlines() if ': ' in s)
meta=dict(res=float(cfg['resolution']),origin=ast.literal_eval(cfg['origin']))
raw=np.asarray(Image.open(p/'map.pgm'))[::-1]
cells=np.where(raw==254,0,np.where(raw==0,100,-1))
ox,oy,_=meta['origin']
area=rectangle((-4.,-.65,4.,7.15))
g=Grid(cells,meta,area)
print('floor',g.floor.sum(),'origin usable:',g.safe((0,0)))
from patrol_frontier import distances
mask=g.floor.copy()
zones=[]
while mask.any():
 a=np.argwhere(mask)[0]
 comp=distances(mask,[tuple(a)])[0]>=0
 zones.append((int(comp.sum()),g.center(a)))
 mask[comp]=False
origin=max(zones)[1]
d=g.from_robot(origin)
dst=g.patrol_point(origin,[origin])
path=[origin]
for i in range(100):
 if math.dist(path[-1],dst)<.04:break
 nxt=g.next_waypoint(path[-1],dst)
 assert g.segment_safe(path[-1],nxt)
 path.append(nxt)
assert math.dist(path[-1],dst)<.04
summary=dict(mode='offline, no motion; start is a test input, not a measured pose',map=p.name,origin=origin,area=area,free=int(g.free.sum()),accessible=int((d>=0).sum()),goal=dst,path=path,segments=len(path)-1,distance_m=round(sum(math.dist(a,b) for a,b in zip(path,path[1:])),3))
print(summary)
(out/'E04-offline.json').write_text(json.dumps(summary,indent=2,default=float))
