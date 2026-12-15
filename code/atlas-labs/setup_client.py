#!/usr/bin/env python3
"""使用 uv（或回退到 venv）在本实验文件夹建立电脑端 Python 3.12 环境。"""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import venv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--notebook', action='store_true', help='同时安装可选的 Notebook 环境')
    parser.add_argument('--index', help='指定 PyPI 镜像源地址，如清华源')
    parser.add_argument('--wheelhouse', type=Path, help='使用本地 wheel 目录离线安装')
    options = parser.parse_args()
    root = Path(__file__).resolve().parent

    uv = shutil.which('uv')
    if uv and not options.wheelhouse:
        cmd = [uv, 'sync', '--project', str(root)]
        if options.notebook:
            cmd.extend(['--extra', 'notebook'])
        if options.index:
            cmd.extend(['--default-index', options.index])
        subprocess.run(cmd, check=True)
        print('客户端环境已通过 uv 准备好。')
        print('uv run client.py --help')
        if options.notebook:
            print('uv run jupyter lab')
        return

    if sys.version_info[:2] != (3, 12):
        raise SystemExit('未检测到 uv，回退模式请使用 Python 3.12 运行，或先安装 uv。')
    environment = root / '.venv'
    venv.EnvBuilder(with_pip=True).create(environment)
    python = environment / ('Scripts/python.exe' if sys.platform == 'win32' else 'bin/python')
    requirements = ['-r', str(root / 'requirements.txt')]
    if options.notebook:
        requirements.extend(['jupyterlab>=4.3,<5', 'ipykernel>=6.29,<7'])
    pip = [str(python), '-m', 'pip', 'install']
    if options.wheelhouse:
        pip.extend(['--no-index', '--find-links', str(options.wheelhouse.resolve())])
    elif options.index:
        pip.extend(['-i', options.index])
    subprocess.run(pip + requirements, check=True)
    executable = r'.venv\Scripts\python.exe' if sys.platform == 'win32' else '.venv/bin/python'
    print('客户端环境已准备好。')
    print(f'{executable} client.py --help')
    if options.notebook:
        print(f'{executable} -m jupyterlab')


if __name__ == '__main__':
    main()
