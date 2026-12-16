"""Offline side-by-side check of gripper displacement, model projection and OAK data.
Reads the actual post-motion sample, and has no serial, ROS or SSH dependencies.
"""
from check_scene import AXES,Scene,MODEL,ROOT,triangles,vec,np,math,json,hashlib,Path
from PIL import Image
from itertools import product
from ast import literal_eval
data_dir=ROOT/'inputs'
verification=(data_dir/'home_a03_hold.txt').read_text(encoding='utf8')
lines=[row for row in verification.splitlines() if 'pos_minmax' in row]
assert len(lines)==5 and 'GROUP003' in verification and 'n 30 ' in verification
held=[literal_eval(l.split('last ')[-1]) for l in lines]
ticks=[h['pos'] for h in held[:4]]
assert all(h['err']==0 and h['torque']==1 for h in held)
earlier=json.loads((data_dir/'home_a03.json').read_bytes())
assert all(abs(a-b)<=1 for a,b in zip(ticks,earlier['all_axes'][-1]['ticks'][:4]))
folder=data_dir/'lift_check_1638'
K=json.loads((folder/'streams.json').read_bytes())['rgb']['k']
d=np.load(folder/'depth.npz')['depth']
im=np.asarray(Image.open(folder/'rgb.jpg').convert('L'))
assert im.shape==d.shape==(480,640)
region=d[245:308,40:112]
edge=[int(np.where(im[y,:200]<75)[0].max()) for y in range(280,295)]
s=Scene()
parts=['omx_link4','omx_link5','omx_gripper_link','omx_gripper_link_sub']
def mesh(n):
    node=s.model.find("link[@name='"+n+"']/collision/geometry/mesh")
    return np.unique(triangles(ROOT/'meshes'/Path(node.get('filename')).name)[0],axis=0)*vec(node.get('scale'))
vs={n:mesh(n) for n in parts}
def pose_for(deg,slide=0.,baseline=ticks):
    q=dict(zip(AXES,[(float(t)-2048)*math.tau/4096 for t in baseline]+[slide]))
    q['omx_joint3']-=math.radians(deg)
    return q
def coordinates(q,base='base_link'):
    T=s.transforms(q)
    obj={}
    for name in parts:
        tf=np.linalg.inv(T[base])@T[name]@s.geoms[name][1]
        obj[name]=vs[name]@tf[:3,:3].T+tf[:3,3]
    return obj
def round_mm(m):return round(1000*float(m),2)
starts=coordinates(pose_for(0))
# Range across both model slide endpoints and a one-tick uncertainty on all four arm joints.
upper=[]
for shifts in product((-1,1),repeat=4):
    for slide in [-.01,.019]:
        projected=coordinates(pose_for(0,slide,np.asarray(ticks)+shifts),'oakd_link')
        pts=np.vstack([projected[part] for part in parts[1:]])
        assert np.min(pts[:,0])>0
        u=K[2]-K[0]*pts[:,1]/pts[:,0]
        upper.append(float(np.max(u)))
rows=[]
for angle in range(31):
    q=pose_for(angle)
    verts=coordinates(q)
    mesh=s.check(q)
    fingers=np.vstack([verts[k] for k in parts[-2:]])
    start_fingers=np.vstack([starts[k] for k in parts[-2:]])
    delta=fingers-start_fingers
    rows.append(dict(model_angle_change_deg=angle,
                     lowest_finger_height_change_mm=round_mm(fingers[:,2].min()-start_fingers[:,2].min()),
                     largest_lateral_displacement_mm=round_mm(np.max(np.linalg.norm(delta[:,:2],axis=1))),
                     largest_displacement_mm=round_mm(np.max(np.linalg.norm(delta,axis=1))),
                     body_mesh_contacts=len(mesh['contacts'])))
proof=dict(scope='Model sensitivity and observation mismatch only. Not a verified path or hardware clearance.',assumptions='Unverified mount. Encoder 2048 at nominal zero. Pinhole camera intrinsics. Paired gripper slide set to nominal zero for displacement, both endpoints for projection.',source=MODEL.name,sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),start=ticks,
           available_depth_px=int(np.count_nonzero(np.isfinite(region)&(region>0))),region_px=int(region.size),depth_region_xyxy=[40,245,112,308],
           depth_min_m=round(float(np.min(d[d>0])),3),raw_edge_median_px=float(np.median(edge)),
           edge_source='median of rightmost dark pixel (gray < 75) in columns 0 to 199 on rows 280 to 294 of lift_check_1638/rgb.jpg',
           model_wrist_finger_rightmost_px=round(max(upper),2),sampled_comparisons=rows)
print(json.dumps(proof,ensure_ascii=False,indent=2))
