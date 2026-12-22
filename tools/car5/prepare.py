"""Create an isolated workstation kit for the already provisioned vehicle 5."""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import prepare_team as team


def prepare(address, root=team.ROOT):
    profile = json.loads((HERE / "profile.json").read_bytes())
    if address:
        profile["robot_address"] = address
    team.validate(profile)  # IPv4 validation also constrains the per-address directory.
    local = root / ".car5" / profile["robot_address"]
    if local.parent.is_symlink() or local.is_symlink():
        raise ValueError("5 号车工具目录不能是符号链接")
    local.mkdir(parents=True, exist_ok=True)
    config = local / "team.json"
    if not config.exists():
        with config.open("x", encoding="utf-8") as out:
            json.dump(profile, out, indent=2)
    if config.is_symlink() or json.loads(config.read_bytes()) != profile:
        raise ValueError(f"{config} 与 5 号车登记不符。请保留录像并把该目录移到别处，再重新生成。")
    team.prepare(local, robot_overlay=HERE / "robot")
    return local


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--address")
    try:
        prepare(parser.parse_args().address)
    except (ValueError, KeyError, OSError) as e:
        raise SystemExit(str(e))
