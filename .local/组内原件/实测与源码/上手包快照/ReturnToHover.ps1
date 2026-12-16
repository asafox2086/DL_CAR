[CmdletBinding(DefaultParameterSetName='Check')]
param(
    [Parameter(ParameterSetName='Check')][switch]$Check,
    [Parameter(ParameterSetName='Operator',Mandatory=$true)][switch]$Operator,
    [switch]$Release,
    [switch]$ResumeTrial
)
$ErrorActionPreference='Stop'
$key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
$mode=if($Operator){'--operator'}else{'--check'}
if($Release -and $ResumeTrial){throw '两次放置不可混用。'}
if($ResumeTrial){
    $mode+='-trial'
    Write-Host '第 3 组 16:07 试夹接续。仅限本次放置，离座停稳后由现场人员核实瓶底承重和净空。回车取消。'
}elseif($Release){
    $mode+='-release'
    Write-Host '第 3 组本次放瓶及回撤。限离座停稳、瓶底已稳固承重、现场有人指导和观察。回车取消，不可预输入。'
}else{
    Write-Host '第 3 组空爪回撤。仅限瓶子已经独立站稳、夹爪完全松开、离座停稳，且原路径净空。'
}
if(-not $Operator){Write-Host '只读检查，不驱动关节。'}
$remote="cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && sha256sum hover_LUjluME4/return_to_hover.py | grep -q '^c2b12301bc4e93f7bcf019fa1775014b64f3974af4a45b34df0bddf017682f48 ' && sha256sum hover_LUjluME4/bottle_pick.py | grep -q '^dd2dbcdc4c6cb6d15f16faa25f2f6d10ca784d39f8ca35b8d41e4dc45a41d8d6 ' && sha256sum hover_LUjluME4/bottle_localize.py | grep -q '^6ee5c409a910331a90644d862ad277abc6b65e6727b5f7bfbb1393d625c3269f ' && sha256sum arm_control.py | grep -q '^092fd80b60fa015eb6be34288fd6a9faa617f55bcc4c6aa1416b9904b5844dc1 ' && sha256sum arm_keyboard.py | grep -q '^d14b759bcd484b346a954c6b67428bb6f7dbd43788ddd2457ecb06298553d4cf ' && source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && export PYTHONPATH=.`:`$PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && exec python3 -B -u hover_LUjluME4/return_to_hover.py $mode"
& ssh -tt -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o BatchMode=yes -o IdentitiesOnly=yes -o ServerAliveInterval=4 -o ServerAliveCountMax=3 -i $key ubuntu@192.168.1.109 $remote
exit $LASTEXITCODE
