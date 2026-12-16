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
from check_scene import fcl, obj, pose, query
def ik(center,slide):
    x,y,z=center-shoulder
    yaw=math.atan2(y,x)
    h=math.hypot(x,y)-tool
    c=(h*h+z*z-L*L-M*M)/(2*L*M)
    if not -1<=c<=1: raise ValueError("unreachable")
    rel=-math.acos(c)
    theta=math.atan2(z,h)-math.atan2(M*math.sin(rel),L+M*math.cos(rel))
    q2=offset-theta
    q3=-offset-rel
    q=dict(zip(AXES,map(float,[yaw,q2,q3,-q2-q3,slide])))
    assert np.linalg.norm(tool_point(q)-center)<1e-7
    return q
def sweep(rad):
    center=p+np.array([rad,0.,0.])
    direction=center-shoulder
    direction[2]=0.
    direction/=np.linalg.norm(direction)
    n=128
    ring=[(rad*math.cos(math.tau*i/n),rad*math.sin(math.tau*i/n)) for i in range(n)]
    v=np.array([[x,y,z] for z in [-.105,.105] for x,y in ring]+[[0,0,-.105],[0,0,.105]],dtype=float)
    faces=[]
    for i in range(n):
        j=(i+1)%n
        faces.extend([[i,j,j+n],[i,j+n,i+n],[2*n,j,i],[2*n+1,i+n,j+n]])
    bottle=fcl.BVHModel()
    bottle.beginModel(len(faces),len(v))
    bottle.addSubModel(v,np.array(faces,dtype=np.int32))
    bottle.endModel()
    fingers={'omx_gripper_link','omx_gripper_link_sub'}
    final=ik(center-direction*.065,.019)
    samples=[]
    for scheme in ['linear','raised']:
        poses=[]
        mid=dict(cur)
        mid.update({AXES[1]:0.,AXES[2]:-.3,AXES[3]:.3})
        swung=dict(mid)
        swung[AXES[0]]=final[AXES[0]]
        points=[cur,final] if scheme=='linear' else [cur,mid,swung,final]
        for first,last in zip(points,points[1:]):
            k=math.ceil(max(abs(first[j]-last[j]) for j in AXES[:4])*180/math.pi)
            for pct in np.linspace(0.,1.,k+1):
                q={j:float(first[j]+(last[j]-first[j])*pct) for j in AXES[:4]}
                q[AXES[-1]]=.019
                f=s.transforms(q)
                cylinder=obj(bottle,pose([center[0],center[1],.105]))
                links={k:obj(g,f[k]@T) for k,(g,T) in s.geoms.items() if k.startswith("omx_")}
                bdist=min(query(v,cylinder)['surface_distance_mm'] for v in links.values())
                collisions=s.check(q)
                moving=[p for p in collisions['pairs'] if p['arm'] not in ('omx_link1','omx_link2')]
                poses.append(dict(contact_pairs=[(h['arm'],h['target']) for h in collisions['contacts']],bottle_mm=bdist,body_mm=min(p['surface_distance_mm'] for p in moving),tcp_mm=mm(tool_point(q))))
        stats=dict(scheme=scheme,n=len(poses),bottle_min_mm=min(x['bottle_mm'] for x in poses),body_min_mm=min(x['body_mm'] for x in poses),collision_count=sum(bool(x['contact_pairs']) or x['bottle_mm']==0 for x in poses),touches=sorted(set(pair for x in poses for pair in x['contact_pairs'])))
        samples.append(dict(stats=stats,samples=poses))
        print(stats,flush=True)
    return samples
out['scope']='Offline body and cylinder mesh tests for transition to nominal pregrasp. Sample spacing <=1 deg. Hypothetical 60 mm diameter. Nominal 2048 zero, jaw assumed open throughout. Camera, lidar, chassis from unverified model. No hand, wiring, self-collision, desk or gripper calibration. Not a command stream.'
out['cases']=sweep(.030)
(here/'transit_comparison.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')
