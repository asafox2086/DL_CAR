"""Offline comparison only, using an uncalibrated model. No motor I/O or trajectory export."""
import json, sys, hashlib, itertools, math
from pathlib import Path
here=Path(__file__).resolve().parent
root=here.parent/'109_20261212'
sys.path.insert(0,str(root/'joint_check_01'/'E03-model-audit'/'collision_offline'))
from check_scene import Scene, MODEL, ROOT, AXES, vec, triangles, np
cfg=json.loads((root/'arm_config.json').read_bytes())
assert cfg['mac']=='e4:5f:01:cf:19:d6' and 'AL02B9AW' in cfg['serial']
assert hashlib.sha256((root/'arm_config.json').read_bytes()).hexdigest()=='a66a3b004bafcfb4898baa0aeef25c75a8179e6975fea50f091c1636450a23e5'
src=json.loads((here/'home_preview_1215.txt').read_text(encoding='utf-8-sig').strip().splitlines()[-1])
assert src['home']==[cfg['home'][str(i)] for i in range(11,16)]
a,b=src['start'][:4],src['home'][:4]
s=Scene()
fingers=['omx_gripper_link','omx_gripper_link_sub']
v={}
for name in fingers:
    node=s.model.find("link[@name='"+name+"']/collision/geometry/mesh")
    v[name]=np.unique(triangles(ROOT/'meshes'/Path(node.get('filename')).name)[0],axis=0)*vec(node.get('scale'))
def sample(t,slide):
    q={n:(float(x)-2048)*math.tau/4096 for n,x in zip(AXES,t)}
    q[AXES[-1]]=slide
    f=s.transforms(q)
    pts=[]
    for n in fingers:
        r=f[n]@s.geoms[n][1]
        pts.append(v[n]@r[:3,:3].T+r[:3,3])
    xyz=np.vstack(pts)
    dz=(xyz[:,2]-f['omx_link1'][2,3])*1000
    cm=s.check(q)
    # Include only the moving arm sections beyond the base turret for proximity results.
    pairs=cm['pairs']
    near={k:round(min(p['surface_distance_mm'] for p in pairs if p['target']==k and p['arm'] not in ['omx_link1','omx_link2']),3) for k in ['base_link','rplidar_link','oakd_link']}
    return dict(z_mm=round(float(dz.min()),3),contacts=[(p['arm'],p['target']) for p in cm['contacts']],moving_parts_min_mm=near)
def summary(rows):
    return dict(n=len(rows),height_min_mm=min(r['z_mm'] for r in rows),low_rel_start_mm=round(min(r['z_mm'] for r in rows)-rows[0]['z_mm'],3),end_rel_start_mm=round(rows[-1]['z_mm']-rows[0]['z_mm'],3),hits=sum(bool(r['contacts']) for r in rows),minimum_mm={k:min(r['moving_parts_min_mm'][k] for r in rows) for k in rows[0]['moving_parts_min_mm']})
out=dict(scope='Unverified nominal mount, model zero=2048, 4 axes only. Finger heights relative to modeled mount plane, not measured deck. Body meshes only. No cable, workcell, load or physical clearance inference.',sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),observed=src,delta_degrees=[round((y-x)*360/4096,2) for x,y in zip(a,b)],jaw_reference_difference_ticks=src['home'][4]-src['start'][4],slide_trials=[])
for slide in [0.,-.01,.019]:
    cache={}
    def get(t):
        key=tuple(round(x,7) for x in t)
        if key not in cache:cache[key]=sample(key,slide)
        return cache[key]
    def edge(x,y):
        n=math.ceil(max(abs(z-w) for z,w in zip(x,y))/10)
        return [get([z+(w-z)*i/n for z,w in zip(x,y)]) for i in range(n+1)]
    entry=dict(slide_m=slide,initial=get(a),final=get(b),simultaneous=summary(edge(a,b)))
    print('start/end and linear',entry,flush=True)
    scores=[]
    for order in itertools.permutations(range(4)):
        t=a.copy()
        rows=[get(t)]
        for i in order:
            u=t.copy()
            u[i]=b[i]
            rows.extend(edge(t,u)[1:])
            t=u
        scores.append(summary(rows))
    entry.update(unique_samples=len(cache),sequences=len(scores),sequences_with_model_contact=sum(bool(row['hits']) for row in scores),lowest_delta_range_mm=[min(r['low_rel_start_mm'] for r in scores),max(r['low_rel_start_mm'] for r in scores)],summary=scores)
    print(slide,len(cache),entry['sequences_with_model_contact'],entry['lowest_delta_range_mm'],flush=True)
    out['slide_trials'].append(entry)
(here/'home_simulation.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')

