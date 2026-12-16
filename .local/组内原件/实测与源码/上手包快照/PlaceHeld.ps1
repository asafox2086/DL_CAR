param([switch]$Check)
$ErrorActionPreference='Stop'
$key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
$mode=if($Check){'--check'}else{'--operator'}
$hash='ad945f63414550ececea8b3fb251dfa6e5fef0221182f8cc7b56a02abf63aafd'
Write-Host '仅用于第 3 组这一次高位持瓶。离座停稳、已恢复原放置环境后使用。'
Write-Host '现场按提示操作。回车取消，Ctrl+C 停止。禁止预输入或重复启动。'
$remote="cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && sha256sum place_held_once.py | grep -q '^$hash ' && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && exec python3 -B -u place_held_once.py $mode"
& ssh -tt -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o BatchMode=yes -o IdentitiesOnly=yes -o ServerAliveInterval=4 -o ServerAliveCountMax=3 -i $key ubuntu@192.168.1.109 $remote
exit $LASTEXITCODE