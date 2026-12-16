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
    rows=[]
    def test(stage,approach,slide,lift):
        target=center-direction*approach+np.array([0.,0.,lift])
        q=ik(target,slide)
        f=s.transforms(q)
        cylinder=obj(bottle,pose([center[0],center[1],.105+lift]))
        links={k:obj(g,f[k]@T) for k,(g,T) in s.geoms.items() if k.startswith('omx_')}
        hits={k:query(v,cylinder) for k,v in links.items()}
        bad=[k for k,v in hits.items() if v['contact'] and k not in fingers]
        contact=sorted(k for k in fingers if hits[k]['contact'])
        check=s.check(q)
        row=dict(stage=stage,modeled_tcp_mm=mm(target),slide_mm=round(slide*1000,4),lift_mm=round(lift*1000,3),finger_clearance_mm=[hits[k]['surface_distance_mm'] for k in sorted(fingers)],finger_contacts=contact,other_bottle_contacts=bad,body_contacts=check['contacts'])
        rows.append(row)
        return len(contact)
    for d in np.linspace(.065,0.,14):
        if test('insert',d,.019,0.):break
    if not rows[-1]['finger_contacts'] and not any(r['body_contacts'] or r['other_bottle_contacts'] for r in rows):
        for sl in np.arange(.01875,-.01001,-.00025):
            if test('close',0.,sl,0.)==2:break
        if len(rows[-1]['finger_contacts'])==2 and not any(r['body_contacts'] or r['other_bottle_contacts'] for r in rows):
            for dz in np.linspace(.005,.03,6):test('lift_attached',0.,sl,dz)
            for dz in np.linspace(.025,0.,6):test('lower_attached',0.,sl,dz)
            for opening in np.linspace(sl,.019,11)[1:]:test('release',0.,opening,0.)
            for d in np.linspace(.005,.065,13):test('retract',d,.019,0.)
    summary=dict(assumed_diameter_mm=round(rad*2000),stages=list(dict.fromkeys(r['stage'] for r in rows)),samples=len(rows),first_bilateral_slide_mm=next((r['slide_mm'] for r in rows if len(r['finger_contacts'])==2),None),max_assumed_lift_mm=max(r['lift_mm'] for r in rows),insert_min_gap_mm=min(min(r['finger_clearance_mm']) for r in rows if r['stage']=='insert'),body_hit_samples=sum(bool(r['body_contacts']) for r in rows),nonfinger_hit_samples=sum(bool(r['other_bottle_contacts']) for r in rows),bilateral_lift_samples=sum(r['stage']=='lift_attached' and len(r['finger_contacts'])==2 for r in rows))
    print(summary,flush=True)
    return dict(summary=summary,rows=rows)
out['scope']='Offline sampled rigid geometry, horizontal tool at detected surface height. Unverified mount. Assumed 210 mm upright 128-sided cylindrical bottle on z=0, moving with tool after two mesh contacts. No friction or lift-force validation. Starts at model pregrasp, excludes transition from actual pose. No actuator commands.'
out['cases']=[sweep(r) for r in [.03,.025,.035]]
(here/'grip_sweep.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')
