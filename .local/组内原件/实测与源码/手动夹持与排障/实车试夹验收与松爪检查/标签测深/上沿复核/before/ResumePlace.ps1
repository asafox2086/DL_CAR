param([switch]$Check)
$ErrorActionPreference='Stop'
$key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
$mode=if($Check){'--check'}else{'--operator'}
$hash='f4823425727d62b25028c5bc8ee5ab7998820d67fa1d0705ac861f3a8858303b'
Write-Host '仅用于本次放置点复核中断。仅限离座停稳且现场人员已核实原放置面、瓶底落稳、净空和手已移开。'
Write-Host '现场按提示操作。回车取消，Ctrl+C 停止。禁止预输入或重复启动。'
$remote="cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && sha256sum resume_place.py | grep -q '^$hash ' && sha256sum bottle_pick.py | grep -q '^edc87f425793e101522156342bd31fd21ba7005ec159df9abc2824cd2ab9a087 ' && sha256sum bottle_localize.py | grep -q '^5b142fa2553341f69fc75b1e82d9ccd1f4a0f8ce073eeb7f1542bd9210b4497b ' && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && exec python3 -B -u resume_place.py $mode"
& ssh -tt -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o BatchMode=yes -o IdentitiesOnly=yes -o ServerAliveInterval=4 -o ServerAliveCountMax=3 -i $key ubuntu@192.168.1.109 $remote
exit $LASTEXITCODE