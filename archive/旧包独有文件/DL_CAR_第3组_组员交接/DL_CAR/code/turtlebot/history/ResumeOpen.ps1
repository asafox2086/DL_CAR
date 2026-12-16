[CmdletBinding()]
param([switch]$Operator)
$ErrorActionPreference = 'Stop'
$mode = if ($Operator) { 'operator' } else { 'check' }
$key = Join-Path $env:USERPROFILE '.ssh/id_ed25519_tb4_start'
$localScript = Join-Path $PSScriptRoot '../robot/bottle_pick.py'
$digest = (Get-FileHash -LiteralPath $localScript -Algorithm SHA256).Hash.ToLowerInvariant()
$remote = "cd ~/tb4_start && grep -Fxq 02:00:00:00:00:03 /sys/class/net/wlan0/address && sha256sum bottle_pick.py | grep -q '^$digest ' && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && OPENBLAS_NUM_THREADS=1 exec python3 -B -u bottle_pick.py --resume-open $mode"
& ssh -tt -o StrictHostKeyChecking=yes -o BatchMode=yes -o IdentitiesOnly=yes -o ConnectTimeout=5 -i $key ubuntu@192.0.2.109 $remote
exit $LASTEXITCODE
