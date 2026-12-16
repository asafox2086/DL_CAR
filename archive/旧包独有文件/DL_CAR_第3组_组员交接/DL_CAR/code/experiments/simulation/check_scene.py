"""Read-only static collision queries in the supplied URDF, never an actuation interface."""
import argparse
import hashlib
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE
RESULTS = HERE / "results"
import fcl
import numpy as np

MODEL = ROOT / "combined_checked_unverified.urdf"
AXES = ("omx_joint1", "omx_joint2", "omx_joint3", "omx_joint4", "omx_gripper")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def vec(values):
    a = np.asarray([float(x) for x in values.split()] if isinstance(values, str) else values, dtype=float)
    require(a.shape == (3,) and np.isfinite(a).all(), "Expected a finite 3-vector")
    return a


def rotation(axis, angle):
    axis = vec(axis)
    require(np.linalg.norm(axis) > 0, "Invalid rotation axis")
    x, y, z = axis / np.linalg.norm(axis)
    K = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3) + math.sin(angle)*K + (1-math.cos(angle))*(K @ K)


def pose(xyz=(0,0,0), rpy=(0,0,0)):
    T = np.eye(4)
    T[:3,3] = vec(xyz)
    for axis, angle in zip(np.eye(3), vec(rpy)):
        T[:3,:3] = rotation(axis, angle) @ T[:3,:3]
    return T


def origin(node):
    p = node.find("origin")
    return pose() if p is None else pose(p.get("xyz","0 0 0"), p.get("rpy","0 0 0"))


def triangles(path):
    if path.suffix == ".stl":
        raw = path.read_bytes()
        n = int.from_bytes(raw[80:84], "little")
        require(len(raw)==84+50*n and n>0, "Expected a binary STL")
        record = np.dtype([("n","<3f4"),("v","<f4",(3,3)),("attr","<u2")])
        v = np.frombuffer(raw,record,offset=84)["v"].reshape((-1,3)).astype(float)
        return v, np.arange(3*n, dtype=np.int32).reshape(-1,3)
    # The supplied bumper has one Z-up metre geometry and one rigid scene transform.
    require(path.name=="bumper_collision.dae", "Unexpected collision mesh")
    doc = ET.parse(path)
    for e in doc.iter():
        e.tag = e.tag.split("}")[-1]
    require(doc.findtext("asset/up_axis")=="Z_UP" and float(doc.find("asset/unit").get("meter"))==1, "Unexpected COLLADA units")
    require(len(doc.findall(".//instance_geometry"))==len(doc.findall(".//triangles"))==1,"Unexpected COLLADA layout")
    node = doc.find(".//node[instance_geometry]")
    T = np.fromstring(node.findtext("matrix"), sep=" ").reshape(4,4)
    require(np.allclose(T[3],[0,0,0,1]),"Invalid transform")
    p = doc.find(".//vertices/input[@semantic='POSITION']").get("source")[1:]
    v = np.fromstring(doc.findtext(f".//source[@id='{p}']/float_array"), sep=" ").reshape(-1,3)
    tri = doc.find(".//triangles")
    stride = max(int(i.get("offset")) for i in tri.findall("input"))+1
    idx = int(tri.find("input[@semantic='VERTEX']").get("offset"))
    faces = np.fromstring(tri.findtext("p"), dtype=np.int32, sep=" ").reshape(-1,stride)[:,idx].reshape(-1,3)
    require(len(faces)==int(tri.get("count")), "Truncated COLLADA")
    return v @ T[:3,:3].T + T[:3,3], faces


def geometry(g, stats):
    if g.tag == "box":
        return fcl.Box(*vec(g.get("size")))
    if g.tag == "sphere":
        return fcl.Sphere(float(g.get("radius")))
    if g.tag == "cylinder":
        return fcl.Cylinder(float(g.get("radius")), float(g.get("length")))
    require(g.tag=="mesh","Unknown collision geometry")
    path = ROOT / "meshes" / Path(g.get("filename")).name
    v, f = triangles(path)
    v *= vec(g.get("scale","1 1 1"))
    require(np.isfinite(v).all() and 0<=f.min()<=f.max()<len(v), "Invalid mesh data")
    mesh = fcl.BVHModel()
    mesh.beginModel(len(f),len(v))
    mesh.addSubModel(np.ascontiguousarray(v),np.ascontiguousarray(f))
    mesh.endModel()
    stats[path.name] = dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(),triangles=len(f))
    return mesh


def obj(g, T):
    return fcl.CollisionObject(g, fcl.Transform(T[:3,:3].copy(), T[:3,3].copy()))


def query(a,b):
    hit = bool(fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()))
    d = 0.0 if hit else fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
    require(math.isfinite(d) and d>=0, "Indeterminate FCL result")
    return {"contact":hit, "surface_distance_mm":round(d*1000,5)}


class Scene:
    def __init__(self):
        self.model = ET.parse(MODEL)
        self.joints = {j.find("child").get("link"):j for j in self.model.findall("joint")}
        self.meshes, self.geoms = {}, {}
        for link in self.model.findall("link"):
            name = link.get("name")
            for c in link.findall("collision"):
                require(name not in self.geoms,"Multiple geometries per link")
                self.geoms[name]=(geometry(c.find("geometry")[0],self.meshes),origin(c))
        require(len(self.geoms)==14 and len(self.meshes)==8, "Unexpected model inventory")

    def transforms(self, q):
        require(set(q)==set(AXES), "Supply the four revolute joint angles (rad) and one finger displacement (m)")
        require(all(type(v) in (float,int) and math.isfinite(v) for v in q.values()), "Invalid joint value")
        frames={"base_link":np.eye(4)}
        def visit(link):
            if link in frames:
                return frames[link]
            j=self.joints[link]
            T=visit(j.find("parent").get("link")) @ origin(j)
            if j.get("type")!="fixed":
                mimic=j.find("mimic")
                if mimic is not None:
                    val=float(mimic.get("multiplier","1"))*q[mimic.get("joint")]+float(mimic.get("offset","0"))
                else:
                    val=q.get(j.get("name"),0.)
                lim=j.find("limit")
                if lim is not None:
                    require(float(lim.get("lower","-inf"))<=val<=float(lim.get("upper","inf")),j.get("name")+" outside model limits")
                axis=vec(j.find("axis").get("xyz"))
                if j.get("type")=="prismatic":
                    T=T @ pose(axis*val)
                else:
                    require(j.get("type") in ("continuous","revolute"),"Unexpected joint type")
                    T[:3,:3]=T[:3,:3] @ rotation(axis,val)
            frames[link]=T
            return T
        for link in self.geoms:
            visit(link)
        return frames

    def check(self, q, boxes=()):
        frames=self.transforms(q)
        objects={link:obj(g,frames[link]@offset) for link,(g,offset) in self.geoms.items()}
        arms={k:v for k,v in objects.items() if k.startswith("omx_")}
        targets={k:v for k,v in objects.items() if k not in arms}
        extras=[]
        for box in boxes:
            size=vec(box["size_m"])
            name=box["name"]
            require(isinstance(name,str) and name and name not in objects and name not in targets and (size>0).all(),"Invalid obstacle")
            g=fcl.Box(*size)
            extras.append(g)
            targets[name]=obj(g,pose(box["center_m"],box.get("rpy_rad",[0,0,0])))
        pairs=[dict(arm=k, target=t, **query(a,b)) for k,a in arms.items() for t,b in targets.items()]
        return dict(scope="offline_model_only", frame="base_link",q=q,boxes=boxes,
                    pair_count=len(pairs),contacts=[p for p in pairs if p["contact"]],
                    closest_by_target={name:min((p for p in pairs if p["target"]==name),key=lambda p:p["surface_distance_mm"]) for name in targets},pairs=pairs)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene_json",type=Path, help="JSON containing q and optional boxes")
    args=parser.parse_args()
    params=json.loads(args.scene_json.read_text(encoding="utf-8-sig"))
    print(json.dumps(Scene().check(**params),ensure_ascii=False,indent=2))
