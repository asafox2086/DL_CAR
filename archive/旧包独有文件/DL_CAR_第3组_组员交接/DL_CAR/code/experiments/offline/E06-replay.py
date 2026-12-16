"""Replay the two measured bottle positions with the project's pure predicates. No ROS / hardware."""
from pathlib import Path
import ast
import json
from types import SimpleNamespace as NS

local=Path(__file__).resolve().parent
robot=local.parents[1]/"turtlebot"/"robot"
base=local.parents[2]/"data"/"recognition"


def functions(name, wanted):
    text = (robot/name).read_text(encoding="utf-8-sig")
    node = ast.parse(text)
    pure = [f for f in node.body if isinstance(f, ast.FunctionDef) and f.name in wanted]
    assert {f.name for f in pure} == set(wanted)
    env = {"__builtins__": dict(zip=zip, abs=abs, all=all, min=min)}
    exec(compile(ast.Module(body=pure, type_ignores=[]), name, "exec"), env)
    return NS(**env)


pick = functions("bottle_pick.py", {"in_pick_region", "same_target"})
snapshot = functions("rgbd_check.py", {"timestamp", "closest_pair"})
settings = ast.parse((robot/"rgbd_check.py").read_text(encoding="utf-8-sig"))
limit = next(ast.literal_eval(n.value) for n in settings.body if isinstance(n, ast.Assign)
             and isinstance(n.targets[0], ast.Name) and n.targets[0].id == "MAX_PAIR_NS")
assert limit == 60_000_000


def frame(t):
    sec, ns = divmod(t, 10**9)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=ns)))


def difference(colors, depths):
    frames = dict(rgb=list(map(frame, colors)), depth=list(map(frame, depths)))
    pair = snapshot.closest_pair(frames, 3_000_000_000)
    return pair[0] if pair else None


assert difference([2_000_000_000], [2_699_840_000]) > limit
assert difference([2_000_000_000, 2_700_000_000], [2_699_840_000]) == 160_000
assert difference([2_000_000_000], [2_060_000_000]) == limit
assert difference([2_000_000_000], [2_060_000_001]) > limit
assert difference([1_000_000_000], [1_000_000_000]) is None
assert difference([], []) is None
streams = json.loads((local/"streams.json").read_bytes())
dt = abs(streams["rgb"]["stamp_ns"]-streams["depth"]["stamp_ns"])
assert dt <= limit and streams["valid_depth"] > 0
prev = json.loads((base/"E05_supported/result.json").read_bytes())["confirmed"]
other = json.loads((base/"E05_probe_B/result.json").read_bytes())["confirmed"]
lines = (base/"E06-static-bottle.txt").read_text(encoding="utf-8-sig").splitlines()
later = json.loads(next(line[6:] for line in lines if line.startswith("depth ")))
assert all(pick.in_pick_region(t) for t in (prev, later, other))
assert pick.same_target(later, prev)
assert not pick.same_target(other, prev)

# Simulate current feedback only, without the actuator interface.
from collections import deque
ast_pick = ast.parse((robot/"bottle_pick.py").read_text(encoding="utf-8-sig"))
contact_class = next(n for n in ast_pick.body if isinstance(n, ast.ClassDef) and n.name=="ContactCheck")
env = {"deque":deque, "__builtins__":{"__build_class__":__build_class__, "len":len,"min":min,"max":max,"RuntimeError":RuntimeError},"__name__":"offline"}
exec(compile(ast.Module(body=[contact_class],type_ignores=[]), "contact", "exec"),env)
tests = {}
for direction in (1, -1):
    begin = 1000
    end = begin + 120*direction
    def motor(step, amps):
        return dict(pos=begin+step*direction,current_ticks=amps*direction,goal=end)
    def detector():
        return env["ContactCheck"](begin, end, direction)
    for case, steps in {"early":[(10,27)]*6, "empty_at_endpoint":[(119,21)]*6,
      "transient":[(65,26)]*3+[(65,0)]+[(64,27)]*3,
      "moving":[(k,25) for k in range(40,80,6)],
      "reversed_current":[(68,-20)]*6}.items():
        checker=detector()
        assert not any(checker.observe(motor(step,amps)) for step,amps in steps)
        tests[f"direction_{direction}_{case}"]="rejected"
    checker=detector()
    assert [checker.observe(motor(step,25)) for step in [62,64,65,64,63]] == [False]*4+[True]
    checker.check_hold(motor(64,19))
    tests[f"direction_{direction}_steady"]="accepted"
    for case, reading in {"slip":motor(95,16),"lost_current":motor(64,0),"goal_changed":dict(motor(64,17),goal=begin)}.items():
        try:
            checker.check_hold(reading)
        except RuntimeError:
            tests[f"direction_{direction}_{case}"]="rejected"
        else:
            raise AssertionError(case)
assert len(tests)==18

print(json.dumps(dict(simulated_gripper_feedback=tests,pair_ns=dt, valid_depth_pixels=streams["valid_depth"],
        elapsed_s=round((later["stamp_ns"]-prev["stamp_ns"])/1e9, 3),
        abs_differences_mm={k:round(abs(later[k]-prev[k])*1000, 3) for k in "xyz"},
        repeated_position_matches=pick.same_target(later,prev),
        different_position_matches=pick.same_target(other,prev),
        previous_sample_in_mission_teaching_window=(.275<=later["x"]<=.325 and abs(later["y"])<=.075)),
        indent=2))
