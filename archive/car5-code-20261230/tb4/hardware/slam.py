#!/usr/bin/env python3
"""Own one foreground SLAM session and cleanly forward a requested stop."""
import fcntl
import os
from pathlib import Path
from tb4.paths import ROOT
import signal
import subprocess
import sys
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_share_directory


def launch_arguments(directory, arguments):
    if any(arg.startswith('params:=') for arg in arguments):
        return arguments
    upstream = Path(get_package_share_directory('turtlebot4_navigation'))/'config'/'slam.yaml'
    config = yaml.safe_load(upstream.read_text())
    params = config['slam_toolbox']['ros__parameters']
    params.update(minimum_time_interval=.65, map_update_interval=1.0, min_laser_range=.2)
    path = Path(directory)/'slam.yaml'
    path.write_text(yaml.safe_dump(config), encoding='utf-8')
    return [f'params:={path}', *arguments]


def main():
    marker = ROOT / 'slam.lock'
    with marker.open('a') as lock, tempfile.TemporaryDirectory(prefix='tb4-slam-') as temporary:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('【停止】本车已有一个手册建图会话。请先结束旧窗口。', flush=True)
            return 2
        requested = False

        def request_stop(_number, _frame):
            nonlocal requested
            requested = True

        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, request_stop)
        child = subprocess.Popen(['ros2','launch','turtlebot4_navigation','slam.launch.py',
                                  'sync:=false',*launch_arguments(temporary, sys.argv[1:])],
                                 start_new_session=True)
        while child.poll() is None and not requested:
            time.sleep(.12)
        if not requested:
            return child.returncode if child.returncode >= 0 else 128-child.returncode
        if child.poll() is None:
            try:
                child.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
        try:
            child.wait(timeout=12)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(child.pid,signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                print('【待处理】SLAM 未及时停止，请检查车端进程。',flush=True)
                return 2
        print('【结束】SLAM 已停止。已保存的地图版本可继续使用。',flush=True)
        return 0

if __name__=='__main__':
    raise SystemExit(main())

