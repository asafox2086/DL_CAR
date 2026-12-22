#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [ "$(id -u)" != 0 ]; then echo '请运行 sudo bash ~/tb4_start/fix_ros_apt.sh';exit 2;fi
. /etc/os-release
if [ "$VERSION_CODENAME" != jammy ]; then echo '本修复仅适用于Ubuntu Jammy，不修改其他版本';exit 2;fi
python3 - <<'PY'
import hashlib,subprocess,datetime,re,shutil
from pathlib import Path
p=Path('ros2-apt-source-jammy.deb')
expected='110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76'
assert hashlib.sha256(p.read_bytes()).hexdigest()==expected,'官方软件源包校验失败，停止'
assert subprocess.check_output(['dpkg-deb','-f',str(p),'Package'],text=True).strip()=='ros2-apt-source'
r=subprocess.run(['dpkg-query','-W','-f=${Status}','ros2-testing-apt-source'],capture_output=True,text=True)
if r.stdout.strip()=='install ok installed':raise SystemExit('存在受包管理器管理的testing源，需先由管理员确认迁移方案，未修改源。')
backup=Path('/root')/('tb4_ros_apt_backup_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'));backup.mkdir()
pattern=re.compile(r'https?://packages\.ros\.org/ros2(?:-testing)?/ubuntu\b')
files=[Path('/etc/apt/sources.list')]+list(Path('/etc/apt/sources.list.d').glob('*.list'))+list(Path('/etc/apt/sources.list.d').glob('*.sources'))
for f in files:
 if not f.exists():continue
 if f.name=='ros2.sources' and f.is_symlink():continue
 old=f.read_text()
 if f.suffix=='.sources':
  parts=re.split(r'(\n\s*\n)',old);new=''.join(part for part in parts if not (re.search(r'^URIs:',part,re.M) and pattern.search(part)))
 else:
  new=''.join('# disabled by tb4 source repair: '+line if re.match(r'^\s*deb(?:-src)?\s',line) and pattern.search(line) else line for line in old.splitlines(keepends=True))
 if old!=new:
  dest=backup/f.relative_to('/');dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(f,dest)
  f.write_text(new);print('已备份并禁用旧ROS源：'+str(f),flush=True)
print('旧源备份：'+str(backup),flush=True)
PY
staging=$(mktemp -d /tmp/tb4-ros-source.XXXXXX)
dpkg-deb -x ./ros2-apt-source-jammy.deb "$staging"
file_backup="/root/tb4_ros_files_backup_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$file_backup"
for old in /usr/share/keyrings/ros2-archive-keyring.gpg /usr/share/ros-apt-source/ros2.sources /etc/apt/sources.list.d/ros2.sources; do
 if [ -e "$old" ] || [ -L "$old" ]; then cp -a --parents "$old" "$file_backup/"; fi
done
install -d /usr/share/ros-apt-source /usr/share/keyrings
install -m 644 "$staging/usr/share/keyrings/ros2-archive-keyring.gpg" /usr/share/keyrings/ros2-archive-keyring.gpg
install -m 644 "$staging/usr/share/ros-apt-source/ros2.sources" /usr/share/ros-apt-source/ros2.sources
if [ -e /etc/apt/sources.list.d/ros2.sources ] || [ -L /etc/apt/sources.list.d/ros2.sources ]; then
 cp -a /etc/apt/sources.list.d/ros2.sources "$staging/previous_ros2.sources"
fi
ln -sfn /usr/share/ros-apt-source/ros2.sources /etc/apt/sources.list.d/ros2.sources
# Only deploy source files here: do not compete for dpkg's installation lock.
apt-get -o APT::Update::Error-Mode=any -o Acquire::Retries=1 -o Acquire::http::Timeout=20 update
echo '【通过】官方ROS源和签名配置已安装，索引严格更新成功。'
apt-cache policy ros-humble-slam-toolbox ros-humble-foxglove-bridge
