[CmdletBinding()]
param(
    [string]$Module='Info',
    [string]$RobotAddress,
    [switch]$NearView,
    [switch]$RecordVideo,
    [switch]$ArmStowed,
    [ValidateSet('jaw-open','jaw-closed','hover','step','seal')][string]$BottleStage
)
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$cfg=Get-Content -LiteralPath (Join-Path $root 'tools\car5\profile.json') -Encoding UTF8 -Raw | ConvertFrom-Json
if ($RobotAddress){$cfg.robot_address=$RobotAddress}
$team=Join-Path $root 'tools\team.ps1'
$hostip=$cfg.robot_address
$oldPath=$env:Path
$oldPythonPath=$env:PYTHONPATH
$oldOutput=[Console]::OutputEncoding
$oldEncoding=$OutputEncoding
$LASTEXITCODE=0
try {
    $OutputEncoding=[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
    if($Module -eq 'Start'){
        Write-Host "5 号车 23009403    ubuntu@$hostip"
        Write-Host '1 登记本机公钥    2 登录    3 综合自检    4 Atlas 识别检查'
        Write-Host '5 比对原车示教    6 取回参考图    7 巡航配置清单    8 全部实验菜单'
        $choices=@{'1'='Enroll';'2'='Login';'3'='Ready';'4'='AtlasCheck';'5'='CompareDemo';'6'='DemoReference';'7'='MissionStatus';'8'='Menu'}
        $answer=Read-Host '选择编号，直接回车退出'
        if(!$answer){return}
        if(!$choices.ContainsKey($answer)){throw '请选择 1～8。'}
        $Module=$choices[$answer]
    }
    $extras=Join-Path $root '本机留档\5号车_23009403\pydeps'
    if(Test-Path -LiteralPath $extras -PathType Container){$env:PYTHONPATH=$extras+';'+$oldPythonPath}
    if(Get-Command py.exe -ErrorAction SilentlyContinue){
        $python=& py.exe -3 -c 'import sys; print(sys.executable)'
        if ($LASTEXITCODE -ne 0){throw '请安装 Python 3.10 或更高版本。'}
        $env:Path=(Split-Path -Parent $python)+';'+$oldPath
    }
    if($Module -in @('Info','Login','Enroll')){
        & $team -Car5Address $hostip -Action $Module
        if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
        if($Module -eq 'Info'){
            Write-Host '5 号车 23009403   Enroll 首次公钥登记   Login 登录   Ready 静态检查与相机准备'
            Write-Host 'Menu 菜单   ArmStatus 五轴状态   CompareDemo 原车记录比对   AtlasCheck 识别复测'
            Write-Host 'AtlasStart -NearView 近距识别   AtlasStop 结束本次后台识别   详情见 docs/car5.md'
        }
        return
    }
    $delegated=@{Car5Address=$hostip;Module=$Module;NearView=$NearView;RecordVideo=$RecordVideo}
    if($BottleStage){$delegated.BottleStage=$BottleStage}
    if($Module -notin @('Ready','ArmStatus','CompareDemo','DemoReference','MissionStatus','AtlasStop','Drive','AtlasStart')){
        & $team @delegated
        if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
        return
    }
    & $team -Car5Address $hostip -Action Info
    $target='ubuntu@'+$hostip
    $key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
    $sshOpts=@('-i',$key,'-o','IdentitiesOnly=yes','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519','-o','ConnectTimeout=6','-o','ServerAliveInterval=10','-o','ServerAliveCountMax=3')
    $guard="grep -Fxq '$($cfg.wlan_mac)' /sys/class/net/wlan0/address && cd ~/tb4_start && test -s car_arm_status.py || exit 92; "
    & ssh.exe @sshOpts -T $target ($guard+'echo CAR5_OK')
    if($LASTEXITCODE -ne 0){throw '无法核对新车无线地址和身份，请检查网络。'}
    switch($Module){
        'Ready' {
            $task='bash run.sh rgbd-check; rgb=$?; if [ $rgb -ne 0 ] && ! tmux has-session -t =g03_5_atlas 2>/dev/null; then bash run.sh rgbd-near; rgb=$?; fi; bash run.sh doctor --seconds 8 --arm; rc=$?; if [ $rgb -ne 0 ]; then rc=$rgb; fi; bash run.sh arm-status; arm=$?; if [ "$rc" -ne 0 ]; then exit "$rc"; fi; exit "$arm"'
            & ssh.exe @sshOpts -T $target ($guard+$task)
        }
        'ArmStatus' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh arm-status') }
        'MissionStatus' {
            $task='for f in arm_config.json bottle_pick_profile.json mission_arm.json mission_zones.json mission_accepted.json; do if test -s "$f"; then echo "FOUND $f"; else echo "MISSING $f"; fi; done'
            & ssh.exe @sshOpts -T $target ($guard+$task)
        }
        'DemoReference' {
            $folder=Join-Path $root ".car5\$hostip"
            Push-Location -LiteralPath $folder
            try {
                $file='reference-'+[guid]::NewGuid().ToString('N')+'.jpg'
                & scp.exe @sshOpts -q ($target+':tb4_group3_23009403/previous_install/reports/demo_pick_20261221/reference.jpg') $file
                if ($LASTEXITCODE -ne 0){throw '参考图传输失败，请检查车端原目录。'}
                if((Get-FileHash -LiteralPath $file -Algorithm SHA256).Hash -ne 'a3505e2f870f23d72c6102932783d48df134113600f06f0a23adce6f5ecd6913'){
                    throw '图片与 5 号车原参考图不符。'
                }
                Write-Host "5 号车原示教参考图 $(Join-Path $folder $file)"
            } finally {Pop-Location}
        }
        'Drive' {
            if(!$ArmStowed){throw '收好并固定机械臂，地面离座且拔掉网线等牵引线后，才可加 -ArmStowed。'}
            & python.exe -B (Join-Path $root ".car5\$hostip\turtlebot\键盘控制.py") --host $hostip --arm-stowed
        }
        'CompareDemo' {
            $diag=Get-Content -LiteralPath (Join-Path $root 'tools\car5\compare_demo.py') -Encoding UTF8 -Raw
            $diag | & ssh.exe @sshOpts -T $target ($guard+'source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && exec python3 -B -u -')
        }
        'AtlasStop' {
            & ssh.exe @sshOpts -T $target ($guard+'if tmux has-session -t =g03_5_atlas 2>/dev/null; then tmux send-keys -t g03_5_atlas:0.0 C-c; else echo "No background bridge. For a foreground session use Ctrl+C in its window."; fi')
        }
        'AtlasStart' {
            & ssh.exe @sshOpts -T $target ($guard+'tmux has-session -t =g03_5_atlas 2>/dev/null')
            if ($LASTEXITCODE -eq 0){
                Write-Host '本次近距识别桥正在运行。若要改成全视野，先用 AtlasStop 关闭后台桥。'
                & $team -Car5Address $hostip -Module AtlasCheck
            }elseif($LASTEXITCODE -eq 1){
                & $team -Car5Address $hostip -Module RgbdNear
                if($LASTEXITCODE -ne 0){throw '请先排查 RGB-D'}
                & $team @delegated
            }else{throw '请检查无线连接或后台会话状态。'}
        }
    }
    if ($LASTEXITCODE -ne 0) {exit $LASTEXITCODE}
} finally {
    $env:PYTHONPATH=$oldPythonPath
    $OutputEncoding=$oldEncoding
    $env:Path=$oldPath
    [Console]::OutputEncoding=$oldOutput
}
