#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
python3 - <<'PY'
import json,hashlib
from pathlib import Path
p=Path('SHA256.json')
if not p.exists():raise SystemExit('【停止】工具包缺少SHA256.json，请重新完整复制。')
for name,expected in json.loads(p.read_text()).items():
 f=Path(name)
 if not f.is_file() or hashlib.sha256(f.read_bytes()).hexdigest()!=expected:raise SystemExit('【停止】工具文件缺失或损坏：'+name)
print('【通过】工具包文件完整')
PY
if [ ! -f /opt/ros/humble/setup.bash ]; then echo '【停止】镜像不含Humble。普通Ubuntu镜像不能直接当作TurtleBot4镜像。';exit 2;fi
if [ ! -f /etc/turtlebot4/setup.bash ]; then echo '【停止】缺少TurtleBot4出厂配置。请核对Lite或Standard官方镜像。';exit 2;fi
source /opt/ros/humble/setup.bash
source /etc/turtlebot4/setup.bash
if [ "${1:-}" = '--install' ]; then
 echo '【准备】安装基础操作依赖，不改网络、ROS域和固件。'
 if ! sudo apt-get -o APT::Update::Error-Mode=any -o Acquire::Retries=1 update; then
  echo "【停止】软件源索引更新失败，未继续使用旧索引安装。若有EXPKEYSIG或ROS的404，请先运行 sudo bash ~/tb4_start/fix_ros_apt.sh";exit 2
 fi
 sudo apt-get -o DPkg::Lock::Timeout=180 --no-remove install -y ./ros2-apt-source-jammy.deb python3-yaml python3-serial python3-opencv python3-numpy psmisc ros-humble-turtlebot4-navigation ros-humble-slam-toolbox ros-humble-nav2-map-server ros-humble-teleop-twist-keyboard ros-humble-dynamixel-sdk
fi
python3 - <<'PY'
from pathlib import Path
import os,json,datetime
p=Path('identity.json');mac=Path('/sys/class/net/wlan0/address').read_text().strip()
new=dict(wlan_mac=mac,domain=os.environ.get('ROS_DOMAIN_ID','0'),ros=os.environ.get('ROS_DISTRO'),created=datetime.datetime.now().isoformat())
if p.exists():
 old=json.loads(p.read_text())
 if old['wlan_mac']!=mac:raise SystemExit('【停止】此工具目录绑定另一台车。请重新部署到独立目录，不覆盖旧身份。')
 print('【通过】原设备身份一致，保留已有配置')
else:p.write_text(json.dumps(new,indent=2)+'\n');print('【完成】记录本车MAC和当前ROS域，不套用旧车33或88')
PY
if ! id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
 sudo usermod -aG dialout "$USER"
 echo '【提示】已添加串口组。退出SSH后重新登录，再测机械臂。'
fi
mkdir -p reports maps
printf '【完成】下一步执行 bash ~/tb4_start/run.sh doctor --repair\n'


if [ -s arm_config.json ]; then
 bash install_arm_home.sh
fi
