#!/usr/bin/env python3
"""Install two known files from the verified Huawei Atlas 200I DK A2 sample."""
from hashlib import sha256
from pathlib import Path
import os
import shutil
import sys
import tempfile
from zipfile import ZipFile


VENDOR_SHA256 = '149a33263912b88a45f4959d76ce61c08821e047c6830881a05adbeccd569613'
FILES = {
    'yolov5s_bs1.om': ('yolo_acl_sample/yolov5s_bs1.om', 15659055),
    'coco_names.txt': ('yolo_acl_sample/infer/coco_names.txt', 621),
}


def install(archive, directory):
    if archive.stat().st_size > 64*1024*1024 or sha256(archive.read_bytes()).hexdigest() != VENDOR_SHA256:
        raise ValueError('样例 SHA256 与本交付包验证过的华为版本不一致')
    directory.mkdir(parents=True, exist_ok=True)
    with ZipFile(archive) as source:
        for output, (entry, size) in FILES.items():
            target = directory / output
            if target.is_file() and target.stat().st_size and os.access(target, os.R_OK):
                print(f'【保留】已有 {target}')
                continue
            item = source.getinfo(entry)
            if item.file_size != size:
                raise ValueError(f'厂商样例文件长度不符：{entry}')
            temporary = None
            try:
                with tempfile.NamedTemporaryFile(dir=directory, prefix='.atlas-model-', delete=False) as file:
                    temporary = Path(file.name)
                    with source.open(item) as data:
                        shutil.copyfileobj(data, file)
                temporary.replace(target)
            finally:
                if temporary is not None and temporary.exists():
                    temporary.unlink()
            print(f'【已安装】{target}')


if __name__ == '__main__':
    try:
        install(Path(sys.argv[1]), Path(sys.argv[2]))
    except (OSError, ValueError, KeyError) as error:
        raise SystemExit(f'【待处理】{error}') from error
