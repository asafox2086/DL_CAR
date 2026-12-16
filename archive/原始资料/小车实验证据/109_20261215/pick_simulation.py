"""Investigate whether a bottle side approach fits a nominal unverified model. Offline only."""
import json, sys, math, hashlib
from pathlib import Path
here=Path(__file__).resolve().parent
root=here.parent/'109_20261212'
sys.path.insert(0,str(root/'joint_check_01'/'E03-model-audit'/'collision_offline'))
from check_scene import Scene, MODEL, ROOT, AXES, vec, triangles, np
s=Scene()
text=(here/'static02.txt').read_text(encoding='utf-8-sig')
obs=json.loads(next(x[6:] for x in text.splitlines() if x.startswith('depth ')))
assert 'stationary_bottle PASS' in text and obs['frame']=='base_link' and obs['point_type']=='bottle_surface'
p=np.array([obs[k] for k in 'xyz'])
q0=dict.fromkeys(AXES,0.)
f=s.transforms(q0)
shoulder=f['omx_link3'][:3,3]
a=f['omx_link4'][:3,3]-shoulder
b=f['omx_link5'][:3,3]-f['omx_link4'][:3,3]
L=np.linalg.norm(a)
M=np.linalg.norm(b)
offset=math.atan2(a[2],a[0])
tool=vec(s.joints['omx_end_effector_link'].find('origin').get('xyz'))[0]
raw=json.loads(next(x[4:] for x in sorted(here.glob('jaw_test_1215a-*.txt'))[-1].read_text(encoding='utf-8-sig').splitlines() if x.startswith('end ')))
t=[raw[str(i)]['pos'] for i in range(11,16)]
def tool_point(q):
    w=s.transforms(q)['omx_link5']
    return w[:3,3]+tool*w[:3,0]
cur={n:(tick-2048)*math.tau/4096 for n,tick in zip(AXES[:4],t)}
cur[AXES[-1]]=0.
def mm(v):return (v*1000).round(2).tolist()
out=dict(scope='Model feasibility, uncalibrated mount and angle offsets. Foreground surface plus hypothetical forward radii. Nominal full slide. No hardware commands. Collision queries cover arm vs robot only, not an approach path or width certification.',model_sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),measured=obs,observed_ticks=t,model_current_tcp_mm=mm(tool_point(cur)),model_shoulder_mm=mm(shoulder),surface_to_model_tcp_mm=round(float(np.linalg.norm(tool_point(cur)-p)*1000),2),cases=[])
for radius in (0,25,30,35):
    target=p+np.array([radius*.001,0,0])
    x,y,z=target-shoulder
    yaw=math.atan2(y,x)
    r=math.hypot(x,y)
    stats=dict(radius_mm=radius,center_mm=mm(target),pitch_samples=181,inside_length=0,within_joint_limits=0,clear_of_modeled_body=0,touching={},max_fk_residual_mm=None)
    valid=[]
    for tilt in range(-90,91):
        angle=math.radians(tilt)
        h=r-tool*math.cos(angle)
        k=z+tool*math.sin(angle)
        c=(h*h+k*k-L*L-M*M)/(2*L*M)
        if not -1<=c<=1:continue
        stats['inside_length']+=1
        for sign in [-1,1]:
            rel=sign*math.acos(c)
            theta=math.atan2(k,h)-math.atan2(M*math.sin(rel),L+M*math.cos(rel))
            q2=offset-theta
            q3=-offset-rel
            q4=angle-q2-q3
            q=dict(zip(AXES,map(float,[yaw,q2,q3,q4,.019])))
            try:pt=tool_point(q)
            except ValueError as e:
                if "outside model limits" in str(e): continue
                raise
            assert np.linalg.norm(pt-target)<1e-7
            stats['within_joint_limits']+=1
            result=s.check(q)
            if result['contacts']:
                for hit in result['contacts']:
                    key=hit['arm']+' / '+hit['target']
                    stats['touching'][key]=stats['touching'].get(key,0)+1
            else:
                valid.append(tilt)
                stats['clear_of_modeled_body']+=1
                stats['max_fk_residual_mm']=max(stats['max_fk_residual_mm'] or 0,round(float(np.linalg.norm(pt-target)*1000),8))
    if valid:stats['tilt_range_deg']=[min(valid),max(valid)]
    out['cases'].append(stats)
(here/'pick_simulation.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(out,ensure_ascii=False))
