"""Check the group archive or reassemble the original working folders offline."""
from __future__ import annotations

import argparse
import base64
import csv
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import shutil
from contextlib import nullcontext
import zlib

ROOT = Path(__file__).resolve().parents[1]
INDEX = ROOT / "archive" / "资料清单.csv"
OUT = ROOT / "还原资料"


def local(root: Path, name: str) -> Path:
    bits = name.split("/")
    if (not bits or any(p in ("", ".", "..") or p.endswith((" ", "."))
                        or any(c in p for c in "\\:\x00") for p in bits)):
        raise ValueError(f"非法路径 {name!r}")
    path = root.joinpath(*bits)
    if not path.resolve().is_relative_to(root.resolve()):
        raise ValueError(f"超出资料目录 {name!r}")
    return path


def checked(name, digest, size=None):
    data = local(ROOT, name).read_bytes()
    if (size is not None and len(data) != size) or sha256(data).hexdigest() != digest:
        raise ValueError(f"请核对文件版本及换行格式 {name}")
    return data


def zip_bytes(source):
    """Keep original ZIP headers and reuse the same source bytes as the loose files."""
    packed = local(ROOT, source).read_bytes()
    for prefix, name, digest, level in json.loads(zlib.decompress(packed)):
        yield base64.b64decode(prefix, validate=True)
        if name:
            data = checked(name, digest)
            if level:
                compressor = zlib.compressobj(level, zlib.DEFLATED, -15)
                data = compressor.compress(data) + compressor.flush()
            yield data


def transfer(pieces, target, expected, length, label):
    hasher = sha256()
    total = 0
    storage = tempfile.TemporaryFile(dir=target.parent) if target else nullcontext()
    with storage as handle:
        for piece in pieces:
            hasher.update(piece)
            total += len(piece)
            if handle is not None:
                handle.write(piece)
        if total != length or hasher.hexdigest() != expected:
            raise ValueError(f"重建摘要不符 {label}，请用 Python 3.12 核对 zlib 版本和原始内容")
        if handle is not None:
            handle.seek(0)
            with target.open("xb") as out:
                shutil.copyfileobj(handle, out, length=1024 * 1024)


def mixed_members(index, target):
    # The historical container also held an unrelated assignment.
    members = json.loads(local(ROOT, index).read_bytes())
    for member, source, digest, size in members:
        data = checked(source, digest, size)
        if target:
            out = local(target, member)
            out.parent.mkdir(parents=True, exist_ok=True)
            with out.open("xb") as f:
                f.write(data)
    return len(members)


def run(restore=False):
    if restore and (OUT.exists() or OUT.is_symlink()):
        raise ValueError("还原资料目录已经存在，请先将它改名保存。")
    with INDEX.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) != len({r["original"] for r in rows}):
        raise ValueError("清单存在重名路径。")
    ordinary = packed = mixed = members = 0
    storage = tempfile.TemporaryDirectory(dir=ROOT, prefix=".restore-") if restore else nullcontext()
    with storage as work:
        for row in rows:
            name = row["original"]
            source = row["source"]
            target = local(Path(work), name) if work else None
            if target:
                target.parent.mkdir(parents=True, exist_ok=True)
            if source.startswith("members:"):
                mixed += 1
                folder = target.with_suffix("") if target else None
                members += mixed_members(source[8:], folder)
                continue
            if source.startswith("zip:"):
                packed += 1
                print("核对压缩包", Path(name).name, flush=True)
                pieces = zip_bytes(source[4:])
            else:
                ordinary += 1
                pieces = (local(ROOT, source).read_bytes(),)
            transfer(pieces, target, row["sha256"], int(row["bytes"]), name)
        if work:
            Path(work).rename(OUT)
    print(f"已核对 {len(rows)} 项。其中直接文件 {ordinary} 份，按原字节重建的 ZIP {packed} 份，"
          f"混合包 {mixed} 份中的小车文件 {members} 份。")
    if restore:
        print("还原位置", OUT)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--restore", action="store_true", help="将旧版小车文件还原到仓库根目录的还原资料文件夹")
    args = parser.parse_args()
    try:
        run(args.restore)
    except (OSError, ValueError, zlib.error, KeyError) as exc:
        raise SystemExit(f"归档校验失败。{exc}") from exc
