param([switch]$Check)
$ErrorActionPreference='Stop'
$key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
$mode=if($Check){'--check'}else{'--operator'}
$hash='f4823425727d62b25028c5bc8ee5ab7998820d67fa1d0705ac861f3a8858303b'
Write-Host '仅用于本次放置点复核中断。仅限离座停稳且现场人员已核实原放置面、瓶底落稳、净空和手已移开。'
Write-Host '现场按提示操作。回车取消，Ctrl+C 停止。禁止预输入或重复启动。'
$remote="cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && sha256sum resume_place.py | grep -q '^$hash ' && sha256sum bottle_pick.py | grep -q '^ad888ec75b10ab5ac1b629efbcc8d8daff51cc0ecacc5d48fc8b01f7df6f38f0 ' && sha256sum bottle_localize.py | grep -q '^9ddadf182fad40b47a851ea0293cc0d03aa6ed3f86efef6e6d5e4730a0a2aabe ' && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && exec python3 -B -u resume_place.py $mode"
& ssh -tt -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o BatchMode=yes -o IdentitiesOnly=yes -o ServerAliveInterval=4 -o ServerAliveCountMax=3 -i $key ubuntu@192.168.1.109 $remote
exit $LASTEXITCODE