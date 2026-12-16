[CmdletBinding(DefaultParameterSetName='Check')]
param(
    [Parameter(ParameterSetName='Check')][switch]$Check,
    [Parameter(ParameterSetName='Operator',Mandatory=$true)][switch]$Operator,
    [switch]$Release
)
$ErrorActionPreference='Stop'
$key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
$mode=if($Operator){'--operator'}else{'--check'}
if($Release){
    $mode+='-release'
    Write-Host '第 3 组本次放瓶及回撤。限离座停稳、瓶底已稳固承重、现场有人指导和观察。回车取消，不可预输入。'
}else{
    Write-Host '第 3 组空爪回撤。仅限瓶子已经独立站稳、夹爪完全松开、离座停稳，且原路径净空。'
}
if(-not $Operator){Write-Host '只读检查，不驱动关节。'}
$remote="cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && sha256sum hover_fTsWnxfi/return_to_hover.py | grep -q '^dc53c5cc92cfe183311bc41e5cf93e5a097f25bd32263179c9bd776a0fd0475e ' && sha256sum bottle_pick.py | grep -q '^edc87f425793e101522156342bd31fd21ba7005ec159df9abc2824cd2ab9a087 ' && sha256sum hover_fTsWnxfi/bottle_localize.py | grep -q '^6ee5c409a910331a90644d862ad277abc6b65e6727b5f7bfbb1393d625c3269f ' && sha256sum arm_control.py | grep -q '^092fd80b60fa015eb6be34288fd6a9faa617f55bcc4c6aa1416b9904b5844dc1 ' && sha256sum arm_keyboard.py | grep -q '^d14b759bcd484b346a954c6b67428bb6f7dbd43788ddd2457ecb06298553d4cf ' && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && export PYTHONPATH=.`:`$PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && exec python3 -B -u hover_fTsWnxfi/return_to_hover.py $mode"
& ssh -tt -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o BatchMode=yes -o IdentitiesOnly=yes -o ServerAliveInterval=4 -o ServerAliveCountMax=3 -i $key ubuntu@192.168.1.109 $remote
exit $LASTEXITCODE
