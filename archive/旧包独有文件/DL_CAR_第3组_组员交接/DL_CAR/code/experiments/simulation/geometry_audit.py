"""Read-only, offline inspection of the archived Group 3 URDF and encoder logs.

Python 3.9+, standard library only. Run python geometry_audit.py to print JSON.
No ROS, hardware, network, writes, trajectories, or calibration parameter exports.
"""
import ast
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
MODEL = HERE / "combined_checked_unverified.urdf"
CONFIG = HERE / "inputs/reference.json"
CAPTURE = HERE / "inputs/E03-live-ranges.json"
LOG = HERE / "inputs/model_log.txt"
SCENE = HERE.parents[1] / "turtlebot" / "robot" / "arm_home_scene.py"


def require(ok, label):
    if not ok:
        raise ValueError(label)


def numbers(text, n):
    v = [float(x) for x in text.split()]
    require(len(v) == n and all(map(math.isfinite, v)), "Bad numeric data")
    return v


def origin(el):
    node = el.find("origin")
    data = node.attrib if node is not None else {}
    return dict(xyz_m=numbers(data.get("xyz", "0 0 0"), 3),
                rpy_rad=numbers(data.get("rpy", "0 0 0"), 3))


def topology(model):
    links = [node.get("name") for node in model.findall("link")]
    joints, incoming = {}, {}
    require(len(set(links)) == len(links), "Duplicate link")
    for j in model.findall("joint"):
        name, kind = j.get("name"), j.get("type")
        parent, child = j.find("parent").get("link"), j.find("child").get("link")
        require(parent in links and child in links, "Unknown link at " + name)
        require(name not in joints and child not in incoming, "Duplicate joint/parent " + name)
        info = dict(parent=parent, child=child, kind=kind, **origin(j))
        if kind != "fixed":
            info["axis"] = numbers(j.find("axis").get("xyz"), 3)
            require(abs(math.hypot(*info["axis"])-1) < 1e-6, "Axis " + name)
            info["unit"] = {"prismatic": "m", "revolute": "rad", "continuous": "rad"}[kind]
            if kind != "continuous":
                info["bounds"] = numbers(" ".join(j.find("limit").get(k)
                                                  for k in ("lower", "upper")), 2)
                require(info["bounds"][0] < info["bounds"][1], "Limits " + name)
        mimic = j.find("mimic")
        if mimic is not None:
            info["follows"] = mimic.get("joint")
            info["factor"], info["offset"] = numbers(
                mimic.get("multiplier", "1") + " " + mimic.get("offset", "0"), 2)
        joints[name], incoming[child] = info, name
    require(set(links)-set(incoming) == {"base_link"}, "Expected one root at base_link")
    for child in links:
        visited = set()
        while child in incoming:
            require(child not in visited, "Cycle at " + child)
            visited.add(child)
            child = joints[incoming[child]]["parent"]
    return joints


def mesh_stats(path, scale):
    buf = path.read_bytes()
    result = dict(file=path.name, sha256=sha256(buf).hexdigest(), scale=scale)
    if path.suffix.lower() == ".stl":
        (count,) = struct.unpack_from("<I", buf, 80)
        require(count > 0 and len(buf) == 84 + count*50, "Triangle count " + path.name)
        rows = struct.iter_unpack("<12fH", buf[84:])
        lo, hi = [math.inf]*3, [-math.inf]*3
        for row in rows:
            require(all(map(math.isfinite, row[:12])), "Nonfinite STL " + path.name)
            for index in range(3):
                values = row[3+index:12:3]
                lo[index] = min(lo[index], *values)
                hi[index] = max(hi[index], *values)
        result["triangles"] = count
        # Axis-aligned bounds in the scaled mesh frame, before link transform.
        result["mesh_extent_mm"] = [[round(a*s*1000, 4) for a, s in zip(p, scale)]
                                    for p in (lo, hi)]
    elif path.suffix.lower() == ".dae":
        dae = ET.fromstring(buf)
        unit = numbers(dae.find("{*}asset/{*}unit").get("meter"), 1)[0]
        require(unit > 0, "DAE units")
        result.update(m_per_unit=unit, up=dae.findtext("{*}asset/{*}up_axis"))
        count = 0
        for t in dae.findall(".//{*}triangles"):
            size = int(t.get("count"))
            stride = 1 + max(int(inp.get("offset", "0")) for inp in t.findall("{*}input"))
            indices = list(map(int, t.findtext("{*}p").split()))
            require(len(indices) == size*3*stride and min(indices) >= 0, "DAE indices")
            count += size
        require(count > 0, "Expected DAE triangle set")
        result["triangles"] = count
    else:
        raise ValueError("Unrecognized collision mesh " + path.name)
    return result


def collisions(model):
    groups = dict(arm=[], body=[], lidar=[], camera=[])
    detail = []
    sources = {}
    for link in model.findall("link"):
        name = link.get("name")
        group = ("arm" if name.startswith("omx_") else "lidar" if name == "rplidar_link"
                 else "camera" if name == "oakd_link" else "body")
        for c in link.findall("collision"):
            geometry = c.find("geometry")
            require(len(geometry) == 1, "Shape count " + name)
            shape = geometry[0]
            row = dict(link=name, shape=shape.tag, **origin(c))
            if shape.tag == "mesh":
                uri = shape.get("filename")
                filename = uri.rsplit("/", 1)[-1]
                require(sources.setdefault(filename, uri) == uri, "Ambiguous mesh " + uri)
                scale = numbers(shape.get("scale", "1 1 1"), 3)
                require(min(scale) > 0, "Invalid mesh scale")
                row.update(uri=uri, **mesh_stats(HERE / "meshes" / filename, scale))
            else:
                keys = {"box": ("size",), "cylinder": ("length", "radius"), "sphere": ("radius",)}[shape.tag]
                for key in keys:
                    v = numbers(shape.get(key), 3 if key == "size" else 1)
                    require(min(v) > 0, "Invalid dimensions " + name)
                    row[key+"_m"] = v if len(v) > 1 else v[0]
            detail.append(row)
            if name not in groups[group]:
                groups[group].append(name)
    require(all(groups.values()), "Incomplete collision groups")
    return dict(link_groups=groups, shape_counts=dict(Counter(row["shape"] for row in detail)),
                mesh_triangles=sum(row.get("triangles", 0) for row in detail), shapes=detail)


def jaws(joints, groups):
    main = joints["omx_gripper"]
    sub = joints["omx_gripper_sub"]
    for j, y_sign in ((main, 1), (sub, -1)):
        require(j["kind"] == "prismatic" and j["parent"] == "omx_link5", "Finger parent")
        require(j["child"] in groups["arm"], "Missing collision finger")
        require(j["axis"] == [0, y_sign, 0] and j["rpy_rad"] == [0, 0, 0], "Finger axes")
    require("follows" not in main and sub.get("follows") == "omx_gripper", "Mimic target")
    require((sub["factor"], sub["offset"]) == (1, 0), "Unexpected mimic law")
    require(main["bounds"] == sub["bounds"], "Unequal jaw intervals")
    a, b = main["xyz_m"], sub["xyz_m"]
    require(a[0] == b[0] and a[2] == b[2] and a[1] == -b[1], "Jaw origins")
    # A kinematic check only. Jaw-link origin spacing is not a measured aperture.
    samples = []
    for q in (main["bounds"][0], 0.0, main["bounds"][1]):
        q_sub = sub["factor"] * q + sub["offset"]
        y_main = a[1] + main["axis"][1]*q
        y_sub = b[1] + sub["axis"][1]*q_sub
        require(y_main > y_sub and abs(y_main+y_sub) < 1e-10, "Jaw symmetry")
        samples.append(dict(q_m=q, q_sub_m=q_sub, origin_spacing_mm=round(1000*(y_main-y_sub), 5)))
    return samples


def review():
    xml = MODEL.read_bytes()
    model = ET.fromstring(xml)
    joints = topology(model)
    geo = collisions(model)
    factors = jaws(joints, geo["link_groups"])
    chain = ["omx_mount_fixed", "omx_world_fixed"] + ["omx_joint"+str(i) for i in range(1, 5)] + ["omx_gripper"]
    require(joints[chain[0]]["parent"] == "base_link", "Arm mount")
    for a, b in zip(chain, chain[1:]):
        require(joints[a]["child"] == joints[b]["parent"], "Arm chain")
    dofs = [n for n, j in joints.items()
            if n.startswith("omx_") and j["kind"] != "fixed" and "follows" not in j]
    require(set(dofs) == set(chain[2:]), "Model has a different set of independent axes")
    source = SCENE.read_text(encoding="utf-8-sig")
    code = ast.parse(source)
    compares = [ast.unparse(n).replace(" ", "") for n in ast.walk(code) if isinstance(n, ast.Compare)]
    tick_check = "0<=lo<hi<=4095" in compares
    config = json.loads(CONFIG.read_bytes())
    snapshot = json.loads(CAPTURE.read_bytes())
    for key in ("mac","serial"):
        require(config[key] == snapshot[key], "Device mismatch " + key)
    require(config["mac"] == "02:00:00:00:00:03" and "GROUP003" in config["serial"], "Group 3 identity")
    axes = []
    for i, joint in enumerate(chain[2:], start=11):
        key = str(i)
        m, = (x for x in snapshot["axes"] if x["id"] == i)
        require(m["accepted"] == config["limits"][key] and m["home"] == config["home"][key], "Record mismatch " + key)
        outside = [tick for tick in [m["home"],*m["accepted"]] if not 0 <= tick <= 4095]
        axes.append(dict(motor_id=i, proposed_model_joint_by_chain_order=joint, unit=joints[joint]["unit"],
                         mode=m["mode"], drive_mode=config["modes"][key], offset_register=config["offsets"][key],
                         recorded_home_tick=m["home"], accepted_neighborhood_ticks=m["accepted"],
                         sampled_ticks=m["range"], outside_original_checker_ticks=outside if tick_check else None))
    text = LOG.read_text(encoding="utf-8-sig")
    live = re.search(r"^model (\S+) ([a-f0-9]{64})\nlinks (\d+) joint_names (.+)$", text, re.M)
    require(live, "Missing archived ROS description summary")
    return dict(
        purpose="Offline model consistency and measurement preparation only",
        offline_model=dict(name=model.get("name"), sha256=sha256(xml).hexdigest(), links=len(model.findall("link")),
                           joints=len(joints), topology=joints, collisions=geo, jaw_model_samples=factors),
        ros_description_record=dict(name=live[1], sha256=live[2], links=int(live[3]), moving_joints=ast.literal_eval(live[4])),
        checker_source=dict(file=SCENE.name, sha256=sha256(SCENE.read_bytes()).hexdigest(),
                            tick_guard="0 <= lo < hi <= 4095" if tick_check else "reinspect source"),
        measured_source=dict(utc=snapshot["checked_utc"], mac=snapshot["mac"], serial=snapshot["serial"],
                             config_sha256=sha256(CONFIG.read_bytes()).hexdigest(),
                             snapshot_sha256=sha256(CAPTURE.read_bytes()).hexdigest()),
        encoder_records=axes)


if __name__ == "__main__":
    print(json.dumps(review(), ensure_ascii=True, indent=2, allow_nan=False))
