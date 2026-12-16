"""Regression tests for the offline static geometry, using virtual fixtures."""
import hashlib
import json
from check_scene import RESULTS, MODEL, AXES, Scene, np, fcl, query, obj, pose


def verify(ok, description):
    if not ok:
        raise AssertionError(description)
    results.append(description)


def save(name, content):
    RESULTS.mkdir(exist_ok=True)
    (RESULTS/name).write_text(json.dumps(content, indent=2, ensure_ascii=False, allow_nan=False)+"\n", encoding="utf-8")


if __name__=="__main__":
    results=[]
    scene=Scene()
    q=dict.fromkeys(AXES,0.0)
    base=scene.check(q)
    verify(base['pair_count']==49 and not base['contacts'], "neutral_49_pairs")
    nearest = base['closest_by_target']
    verify(abs(nearest['base_link']['surface_distance_mm'] - 28.8) < 0.1, "neutral_chassis_reference")
    verify(abs(nearest['rplidar_link']['surface_distance_mm'] - 6.0) < 0.1, "neutral_lidar_reference")
    verify(abs(nearest['oakd_link']['surface_distance_mm'] - 29.31) < 0.1, "neutral_camera_reference")
    boxes=[
        dict(name="virtual_near",center_m=[0.27,-0.04,0.31],size_m=[.04,.04,.04]),
        dict(name="virtual_far",center_m=[1.27,-0.04,0.31],size_m=[.04,.04,.04]),
    ]
    fixture=scene.check(q,boxes)
    verify(fixture['pair_count']==63,"fixture_63_pairs")
    verify([(x['arm'],x['target']) for x in fixture['contacts']]==[("omx_gripper_link","virtual_near")],"near_fixture_touch")
    verify(fixture['closest_by_target']['virtual_far']['surface_distance_mm']>900,"far_fixture_gap")
    geometry=fcl.Box(.1,.1,.1)
    A=obj(geometry,pose())
    B=obj(geometry,pose([.15,0,0]))
    verify(abs(query(A,B)["surface_distance_mm"] - 50)<1e-5, "analytic_50mm_gap")
    f=scene.transforms(dict(q,omx_gripper=0.005))
    verify(abs(f["omx_gripper_link"][1,3]-f["omx_gripper_link_sub"][1,3]-0.052)<1e-9,"opposite_finger_mimic")
    f=scene.transforms(dict(q,omx_joint1=np.pi/2))
    verify(np.allclose(f["omx_gripper_link"][:3,3],[-0.005,0.1697,0.3125]),"joint_rotation_in_local_frame")
    for desc,bad in [
        ("reject_extra_keys",dict(q,unknown=1.)),
        ("reject_missing_joint",{}),
        ("reject_nan",dict(q,omx_gripper=float('nan'))),
        ("reject_out_of_model_limit",dict(q,omx_joint2=2.)),
    ]:
        try:
            scene.transforms(bad)
        except ValueError:
            results.append(desc)
        else:
            raise AssertionError(desc)
    save("neutral.json",dict(q=q))
    save("fixtures.json",dict(q=q,boxes=boxes))
    save("neutral_result.json",base)
    save("fixtures_result.json",fixture)
    data=dict(scope="offline_model_only",model_sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),
              versions={"python-fcl":fcl.__version__,"numpy":np.__version__},meshes=scene.meshes,
              count=len(results),passed=results)
    save("regression.json",data)
    print("PASS",len(results))
