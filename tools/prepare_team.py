"""Build a member's local copy of the Group 3 kit. No SSH, deployment or motion."""
from __future__ import annotations

import argparse
import base64
from hashlib import sha256
import ipaddress
import json
from pathlib import Path
import re
import tempfile

ROOT = Path(__file__).resolve().parents[1]
KIT = ROOT / "code/turtlebot"
EXAMPLE = Path(__file__).with_name("team.example.json")
LOCAL = ROOT / ".local"


def digest(data: bytes) -> str:
    return sha256(data).hexdigest()


def public_key(text: str) -> bytes:
    prefix = b"\x00\x00\x00\x0bssh-ed25519\x00\x00\x00\x20"
    if not re.fullmatch(r"ssh-ed25519 [A-Za-z0-9+/]{68}", text):
        raise ValueError("需要经过核对的 ED25519 主机公钥，格式为 ssh-ed25519 加空格和公钥正文。")
    blob = base64.b64decode(text.split()[1], validate=True)
    if not blob.startswith(prefix) or len(blob) != len(prefix) + 32:
        raise ValueError("主机公钥格式不符。")
    return blob


def validate(cfg):
    template = json.loads(EXAMPLE.read_bytes())
    if not isinstance(cfg, dict) or set(cfg) != set(template):
        raise ValueError("只允许 team.example.json 中的七项配置。密码、令牌和个人私钥独立管理。")
    for key, value in cfg.items():
        if not isinstance(value, str) or not value or value == template[key]:
            raise ValueError(f"请补齐组内登记值 {key}。")
    ranges = [ipaddress.ip_network(c) for c in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")]
    for field in ("robot_address", "atlas_address"):
        ip = ipaddress.IPv4Address(cfg[field])
        if not any(ip in r for r in ranges):
            raise ValueError(f"{field} 应为实验室局域网 IPv4。")
    if not re.fullmatch(r"(?:[0-9a-f]{2}:){5}[0-9a-f]{2}", cfg["wlan_mac"]):
        raise ValueError("无线网卡标识应为小写十六进制。")
    if not re.fullmatch(r"usb-FTDI_FT232R_USB_UART_[a-zA-Z0-9]+-if00-port0", cfg["arm_serial"]):
        raise ValueError("机械臂的 /dev/serial/by-id 名称格式不符。")
    if not re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}", cfg["atlas_user"]):
        raise ValueError("板端用户名格式不符。")
    if (cfg["robot_address"] == cfg["atlas_address"] or
            public_key(cfg["robot_ed25519"]) == public_key(cfg["atlas_ed25519"])):
        raise ValueError("小车与板卡的主机地址和主机公钥须分别登记。")
    return template


def build_files(cfg, *, robot_overlay=None):
    template = validate(cfg)
    subst = {template[k].encode(): cfg[k].encode() for k in template if k != "robot_ed25519"}
    robot_dir = robot_overlay or KIT / "robot"
    manifest = json.loads((robot_dir / "SHA256.json").read_bytes())
    scripts = [p.name for p in KIT.iterdir() if p.is_file()
               and p.suffix in {".py", ".cmd", ".ps1", ".service"}
               and not p.name.startswith("test_")
               and p.name not in {"return_to_hover.py", "finish_supported_keys.py", "home_route_review.py"}]
    names = ["robot/" + k for k in manifest] + scripts
    names += ["Atlas/" + p.name for p in (KIT / "Atlas").iterdir() if p.suffix in {".py", ".sh"}]
    result = {}
    for path in names:
        source = KIT / path
        allowed = KIT
        if path.startswith("robot/") and robot_overlay is not None:
            if Path(path).name != path[len("robot/"):]:
                raise ValueError("车端清单只接受文件名。")
            override = robot_overlay / source.name
            if override.is_file():
                source, allowed = override, robot_overlay
        if source.is_symlink() or not source.resolve().is_relative_to(allowed.resolve()):
            raise ValueError("源文件路径超出工具包。")
        data = source.read_bytes()
        if path.startswith("robot/") and digest(data) != manifest[source.name]:
            raise ValueError(f"{path} 摘要变化。请核对代码及换行格式。")
        if source.suffix != ".deb":
            for placeholder, value in subst.items():
                data = data.replace(placeholder, value)
        result[path] = data
    recovery = (KIT / "history/ResumeOpen.ps1").read_bytes()
    if recovery.count(b"../robot/bottle_pick.py") != 1:
        raise ValueError("请核对松爪中断脚本的相对路径。")
    for placeholder, value in subst.items():
        recovery = recovery.replace(placeholder, value)
    result["ResumeOpen.ps1"] = recovery.replace(b"../robot/bottle_pick.py", b"robot/bottle_pick.py")
    # Propagate the file hashes across both existing recording checks.
    for dep, caller in (("robot/atlas_trial_record.py", "robot/atlas_trial_ready.sh"),
                        ("robot/atlas_trial_ready.sh", "run_modules.ps1")):
        before = manifest[Path(dep).name].encode()
        if result[caller].count(before) != 1:
            raise ValueError(f"录像依赖变动，请核对 {caller}。")
        result[caller] = result[caller].replace(before, digest(result[dep]).encode())
    hashes = {name: digest(result["robot/" + name]) for name in manifest}
    result["robot/SHA256.json"] = (json.dumps(hashes, indent=2) + "\n").encode()
    return result


def prepare(local=LOCAL, check=False, *, robot_overlay=None):
    config = local / "team.json"
    if not config.is_file():
        raise ValueError("缺少 .local/team.json，请从组内交接包取得本组登记表。")
    cfg = json.loads(config.read_bytes())
    files = build_files(cfg, robot_overlay=robot_overlay)
    target = local / "turtlebot"
    if target.is_symlink():
        raise ValueError("工具目录不能是符号链接。")
    if target.exists() or check:
        for name, data in files.items():
            path = target / name
            if not path.is_file() or path.read_bytes() != data:
                raise ValueError(f"{name} 与登记配置或源码不一致。保留原目录和录像，按交接指南另建副本。")
    else:
        with tempfile.TemporaryDirectory(dir=local) as scratch:
            work = Path(scratch) / "turtlebot"
            for name, data in files.items():
                out = work / name
                out.parent.mkdir(exist_ok=True, parents=True)
                out.write_bytes(data)
            work.rename(target)
    for label in ("robot", "atlas"):
        raw = public_key(cfg[label + "_ed25519"])
        print(label, "SHA256:" + base64.b64encode(sha256(raw).digest()).decode().rstrip("="))
    print(f"本地工具已核对，共 {len(files)} 份文件。现场数据目录为 {target}。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="只读复核已生成的本地工具")
    args = parser.parse_args()
    try:
        prepare(check=args.check)
    except (OSError, ValueError, KeyError) as error:
        raise SystemExit(str(error))
