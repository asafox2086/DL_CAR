"""Verify the public package on a PC. No ROS, devices, network or motion commands."""
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

CODE = Path(__file__).resolve().parent
ROOT = CODE.parent
BOT = CODE / "turtlebot"
DATA = ROOT / "data"


def read(file):
    return json.loads(file.read_bytes())


def check(actual, expected, label):
    if actual != expected:
        raise ValueError(f"{label}: {actual!r} != {expected!r}")


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def check_bundle():
    robot = BOT / "robot"
    checksums = read(robot / "SHA256.json")
    check(len(checksums), 47, "public robot manifest size")
    for name, digest in checksums.items():
        check(sha(robot / name), digest, name)
    for script, dependency in (
        (BOT / "run_modules.ps1", robot / "atlas_trial_ready.sh"),
        (robot / "atlas_trial_ready.sh", robot / "atlas_trial_record.py"),
        (robot / "fix_ros_apt.sh", robot / "ros2-apt-source-jammy.deb"),
    ):
        check(sha(dependency) in script.read_text(encoding="utf-8-sig"), True, script)
    print("车端程序 47 个文件及录像、软件源摘要一致。")


def check_drive():
    odometry = commands = 0
    for run in read(DATA / "robot/movement-summary.json"):
        name = run["folder"]
        raw = read(DATA / "drive" / name / "drive.json")
        rows = raw["odom"]
        start, end = rows[0], rows[-1]
        odometry += len(rows)
        commands += len(raw["commands"])
        check(round(math.dist(start[2:4], end[2:4]) * 100, 3), run["cm"], name)
        check(round(math.degrees(end[4] - start[4]), 3), run["degrees"], name)
        check(end[5:7], run["final_speeds"], name)
        check(len(raw["frames"]), run["frames"], name)
    check((odometry, commands), (1224, 264), "drive records")
    print("4 段底盘原始记录与位移、转角、速度及帧数一致。")


def check_arm():
    fixtures = BOT / "fixtures"
    observations = BOT / "arm_observations"
    config = fixtures / "arm_config.json"
    traces = sorted(observations.glob("arm_trace_*Z.json"))
    rows = 0
    for trace in traces:
        data = read(trace)
        check(data["config_sha256"], sha(config), trace)
        for field in ("mac", "serial"):
            check(data[field], read(config)[field], trace)
        rows += len(data["samples"])
    check((len(traces), rows), (25, 6318), "arm records")
    summaries = sorted(observations.glob("*.angles.json"))
    check(len(summaries), 6, "angle summaries")
    for file in summaries:
        summary = read(file)
        check(sha(observations / summary["source"]), summary["sha256"], file)
    teaching = fixtures / "teaching"
    profile = read(teaching / "bottle_pick_profile.json")
    check(profile, dict(read(teaching / "bottle_pick_draft.json"), sealed=True), "sealed profile")
    published = read(DATA / "robot/teaching.json")
    check({k: profile[k] for k in published}, published, "teaching data")
    jaw = CODE / "experiments/offline/jaw"
    for photo in read(jaw / "photo_index.json"):
        check(sha(jaw / photo["file"]), photo["package_sha256"], photo["file"])
    print("25 段关节轨迹、6318 组采样、6 份角度表、两张近照及六步示教记录一致。")


def offline_checks():
    program = ROOT / "report/verify.py"
    subprocess.run([sys.executable, "-B", str(program)], cwd=program.parent, check=True)
    replay = CODE / "experiments/offline/E06-replay.py"
    output = subprocess.check_output([sys.executable, "-B", str(replay)], cwd=replay.parent)
    check(json.loads(output), read(DATA / "robot/E06-replay-result.json"), "grasp replay")
    print("识别与夹持判据回放结果和归档 JSON 一致。")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("请使用 Python 默认断言模式。")
    check_bundle()
    check_drive()
    check_arm()
    offline_checks()
