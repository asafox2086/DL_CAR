param([switch]$Check)
$ErrorActionPreference='Stop'
$key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
$mode=if($Check){'--check'}else{'--operator'}
$hash='0e55144f8bed00ddc570ed0b6514b6bce485c841a434bddbe904208237428633'
Write-Host '仅限本次已放稳的瓶子。保持停车，核对桌面独立承重、手离开后按提示松爪。'
Write-Host '现场按提示操作。回车取消，Ctrl+C 停止。禁止预输入或重复启动。'
$remote="cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && sha256sum release_here.py | grep -q '^$hash ' && sha256sum bottle_pick.py | grep -q '^07958039f249527e5c150a31fdb1a9ef86f6cc8ddca4a29ef07bbdf83a8e24b3 ' && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && exec python3 -B -u release_here.py $mode"
& ssh -tt -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o BatchMode=yes -o IdentitiesOnly=yes -o ServerAliveInterval=4 -o ServerAliveCountMax=3 -i $key ubuntu@192.168.1.109 $remote
exit $LASTEXITCODE