"""Open the encrypted Group 3 course kit into .local without printing credentials."""
from __future__ import annotations

import argparse
import base64
import io
import hashlib
import json
from pathlib import Path
import stat
import zipfile

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

import prepare_team

HEADER = b"DL_CAR:group3:course-kit:v1\n"
SEALED = prepare_team.ROOT / "access" / "group3.bin"


def decrypt(blob: bytes, unlock: bytes, part=None):
    key = base64.b64decode(unlock.strip(), validate=True)
    header = HEADER if part is None else HEADER + part.encode('ascii') + b'\n'
    if len(key) != 32 or not blob.startswith(header):
        raise ValueError("文件格式不符。")
    pos = len(header)
    data = AESGCM(key).decrypt(blob[pos:pos+12], blob[pos+12:], header)
    out = {}
    with zipfile.ZipFile(io.BytesIO(data)) as source:
        for entry in source.infolist():
            path = entry.orig_filename
            parts = path.split("/")
            if (path != "team.json" and (len(parts) < 2 or parts[0] != "组内原件")
                    or any(not p or p in (".", "..") or p.endswith((" ", "."))
                           or any(ch in p for ch in "\\:\x00") or Path(p).is_reserved() for p in parts)
                    or stat.S_ISLNK(entry.external_attr >> 16) or path in out):
                raise ValueError("接入包内有异常路径。")
            out[path] = source.read(entry)
    if part is None:
        prepare_team.validate(json.loads(out["team.json"]))
    elif "team.json" in out:
        raise ValueError("原始记录中不允许携带部署配置。")
    return out


def install(items, local=prepare_team.LOCAL):
    if local.is_symlink():
        raise ValueError("请使用本机独立目录。")
    local.mkdir(exist_ok=True)
    for name, data in items.items():
        target = local / name
        if (not target.resolve().is_relative_to(local.resolve()) or target.is_symlink()
                or target.exists() and (not target.is_file() or target.read_bytes() != data)):
            raise ValueError("本机已有不同的资料，请先保留 .local 目录，再用新的目录接手。")
    for name, data in items.items():
        target = local / name
        if not target.exists():
            target.parent.mkdir(exist_ok=True, parents=True)
            with target.open("xb") as stream:
                stream.write(data)
    prepare_team.prepare(local)


def main():
    parser = argparse.ArgumentParser(description="用组内单独发放的解锁文件还原本车登记信息、课程原件与本地工具。")
    parser.add_argument("unlock", type=Path, help="组内解锁文件的路径，请保存在仓库外")
    parser.add_argument("--records", action="store_true", help="同时恢复原始试验记录、视频和源码快照")
    args = parser.parse_args()
    if args.unlock.resolve().is_relative_to(prepare_team.ROOT.resolve()):
        raise SystemExit("请将解锁文件保存在仓库以外。")
    try:
        unlock = args.unlock.read_bytes()
        items = decrypt(SEALED.read_bytes(), unlock)
        if args.records:
            parts = json.loads(items["组内原件/分卷索引.json"])
            for i, expected in enumerate(parts, 1):
                name = f"records-{i:02d}.bin"
                blob = SEALED.with_name(name).read_bytes()
                if hashlib.sha256(blob).hexdigest() != expected:
                    raise ValueError(f"请重新下载 {name}，文件摘要与本版不符。")
                extra = decrypt(blob, unlock, name)
                if extra.keys() & items.keys():
                    raise ValueError("分卷内存在重名文件。")
                items.update(extra)
        install(items)
    except (InvalidTag, KeyError, zipfile.BadZipFile):
        raise SystemExit("接入包或解锁文件不匹配，请核对组内发放的版本。")
    except (ValueError, OSError) as error:
        raise SystemExit(f"还原失败。{error}")
    print("课程原件位于 .local/组内原件。接下来在仓库根目录运行 .\\tools\\team.ps1 -Action Login。")


if __name__ == "__main__":
    main()
