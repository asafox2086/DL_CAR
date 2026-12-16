"""Relative finger height sensitivity. Offline only; no hardware or command export.

Assumptions: URDF axes, model joint zero at tick 2048, level mount.
Stored finger encoder is deliberately excluded. Not a clearance measurement.
"""
from check_scene import AXES, Scene, ROOT, MODEL, triangles, vec, np, math, json, hashlib, Path
import itertools

def run():
    s=Scene()
    path=ROOT/'inputs'/'jaw_step_1626.json'
    cfgpath=ROOT/'inputs'/'reference.json'
    cfg=json.loads(cfgpath.read_bytes())
    trial=json.loads(path.read_bytes())
    ref=cfg['home']
    if (trial['mac'],trial['port']) != (cfg['mac'],cfg['serial']):
        raise ValueError('Identity mismatch')
    axes=[str(i) for i in range(11,15)]
    start=np.array([trial['before'][k]['pos'] for k in axes])
    goal=np.array([ref[k] for k in axes])
    bodies=['omx_gripper_link','omx_gripper_link_sub']
    def local_vertices(name):
        node=s.model.find("link[@name='"+name+"']/collision/geometry/mesh")
        v=triangles(ROOT/'meshes'/Path(node.get('filename')).name)[0]
        return np.unique(v,axis=0)*vec(node.get('scale'))
    vs={name:local_vertices(name) for name in bodies}
    def height(ticks,slide=0.0):
        q={name:(float(t)-2048)*math.tau/4096 for name,t in zip(AXES,ticks)}
        q[AXES[-1]]=slide
        frames=s.transforms(q)
        zmin=[]
        for name in vs:
            tr=frames[name]@s.geoms[name][1]
            zmin.append(float(np.min(vs[name]@tr[2,:3])+tr[2,3]))
        return (min(zmin)-frames['omx_link1'][2,3])*1000
    h0=height(start)
    def mm(x):return round(float(x),3)
    changes={}
    for j,k in enumerate(axes):
        trial_pose=start.copy()
        step=10*np.sign(goal[j]-start[j])
        trial_pose[j]+=step
        changes[k]={'relative_height_mm':mm(height(trial_pose)-h0)}
    cache={}
    def h(q):
        a=tuple(q)
        if a not in cache:cache[a]=height(q)
        return cache[a]
    cases={}
    for order in itertools.permutations(range(4)):
        obs=[h0]
        q=start.copy()
        for j in order:
            target=q.copy()
            target[j]=goal[j]
            obs.extend(h(x) for x in np.linspace(q,target,51)[1:])
            q=target
        cases['-'.join(axes[i] for i in order)]=dict(low_mm=mm(min(obs)-h0),high_mm=mm(max(obs)-h0))
    spread=max(abs(height(p,g)-height(p)) for p in [start,goal] for g in [-.01,.019])
    assert spread<1e-4
    assert len(cases)==24
    return dict(scope='Offline sensitivity; no real clearance or execution approval',inputs=[dict(name=f.name,sha256=hashlib.sha256(f.read_bytes()).hexdigest()) for f in [MODEL,cfgpath,path]],hypothesis='Model joint axes, 2048 at zero, level mount. Height relative to start. Finger slide at model zero. Other obstacles and loads excluded.',sampled_13_axis_start= int(start[2]),tick_count_perturbation_toward_reference=10,heights=changes,order_comparisons=cases,samples_per_joint=51,samples_unique=len(cache),end_change_mm=mm(height(goal)-h0))
if __name__=='__main__':
    print(json.dumps(run(),ensure_ascii=False,indent=2))
