[CmdletBinding()]
param(
    [string]$Module='Info',
    [string]$RobotAddress
)
$ErrorActionPreference='Stop'
$root=$PSScriptRoot
$cfg=Get-Content -LiteralPath (Join-Path $root 'tools\car5\profile.json') -Encoding UTF8 -Raw | ConvertFrom-Json
if ($RobotAddress){$cfg.robot_address=$RobotAddress}
$team=Join-Path $root 'tools\team.ps1'
$hostip=$cfg.robot_address
$oldOutput=[Console]::OutputEncoding
$oldEncoding=$OutputEncoding
$LASTEXITCODE=0
try {
    $OutputEncoding=[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
    if($Module -in @('Start','Menu')){
        Write-Host "5 号车 23009403    ubuntu@$hostip"
        Write-Host '1 登记本机公钥    2 登录    3 综合自检    4 Atlas 识别检查'
        Write-Host '5 比对原车示教    6 取回参考图    7 巡航配置清单    8 机械臂状态'
        Write-Host '9 恢复本车定点抓取标定    10 补测原工位瓶身三维坐标'
        $choices=@{'1'='Enroll';'2'='Login';'3'='Ready';'4'='AtlasCheck';'5'='CompareDemo';'6'='DemoReference';'7'='MissionStatus';'8'='ArmStatus';'9'='RestorePick';'10'='BottleTarget'}
        $answer=Read-Host '选择编号，直接回车退出'
        if(!$answer){return}
        if(!$choices.ContainsKey($answer)){throw '请选择 1～10。'}
        $Module=$choices[$answer]
    }
    if($Module -in @('Info','Login','Enroll')){
        & $team -Car5Address $hostip -Action $Module
        if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
        if($Module -eq 'Info'){
            Write-Host '5 号车 23009403   Enroll 首次公钥登记   Login 登录   Ready 静态检查与相机准备'
            Write-Host 'Menu 原车菜单   ArmStatus 五轴状态   CompareDemo 原车记录比对   AtlasCheck 识别复测'
            Write-Host 'RestorePick 原车定点标定    BottleTarget 补采原工位三维坐标'
            Write-Host '本车已使用原车程序。登录后进入 ~/tb4_start，详见 docs/car5.md'
        }
        return
    }
    & $team -Car5Address $hostip -Action Info
    $target='ubuntu@'+$hostip
    $key=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
    $sshOpts=@('-i',$key,'-o','IdentitiesOnly=yes','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519','-o','ConnectTimeout=6','-o','ServerAliveInterval=10','-o','ServerAliveCountMax=3')
    $guard="grep -Fxq '$($cfg.wlan_mac)' /sys/class/net/wlan0/address && cd ~/tb4_start && test -s run.sh && test -s demo_pick.py || exit 92; "
    & ssh.exe @sshOpts -T $target ($guard+'echo CAR5_OK')
    if($LASTEXITCODE -ne 0){throw '无法核对新车无线地址和身份，请检查网络。'}
    switch($Module){
        'Ready' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh doctor --seconds 8 --arm') }
        'ArmStatus' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh arm-check') }
        'AtlasCheck' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh atlas-check') }
        'RgbdCheck' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh rgbd-check') }
        'Bottle3D' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh bottle-3d') }
        'ArmHomeStatus' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh arm-home-status') }
        'ArmHomeCheck' { & ssh.exe @sshOpts -T $target ($guard+'exec bash run.sh arm-home-check') }
        'MissionStatus' {
            $task='for f in arm_config.json bottle_pick_profile.json mission_arm.json mission_zones.json mission_accepted.json; do if test -s "$f"; then echo "FOUND $f"; else echo "MISSING $f"; fi; done'
            & ssh.exe @sshOpts -T $target ($guard+$task)
        }
        'DemoReference' {
            $folder=Join-Path $root ".car5\$hostip"
            New-Item -ItemType Directory -Path $folder -Force | Out-Null
            Push-Location -LiteralPath $folder
            try {
                $file='reference-'+[guid]::NewGuid().ToString('N')+'.jpg'
                & scp.exe @sshOpts -q ($target+':tb4_start/reports/demo_pick_20261221/reference.jpg') $file
                if ($LASTEXITCODE -ne 0){throw '参考图传输失败，请检查车端原目录。'}
                if((Get-FileHash -LiteralPath $file -Algorithm SHA256).Hash -ne 'a3505e2f870f23d72c6102932783d48df134113600f06f0a23adce6f5ecd6913'){
                    throw '图片与 5 号车原参考图不符。'
                }
                Write-Host "5 号车原示教参考图 $(Join-Path $folder $file)"
            } finally {Pop-Location}
        }
        {$_ -in @('RestorePick','BottleTarget')} {
            $stage=if($Module -eq 'RestorePick'){'restore'}else{'target'}
            $reader=Get-Content -LiteralPath (Join-Path $root 'tools\car5\restore_demo.py') -Encoding UTF8 -Raw
            $reader | & ssh.exe @sshOpts -T $target ($guard+"source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && exec python3 -B -u - $stage")
        }
        'CompareDemo' {
            $diag=Get-Content -LiteralPath (Join-Path $root 'tools\car5\compare_demo.py') -Encoding UTF8 -Raw
            $diag | & ssh.exe @sshOpts -T $target ($guard+'source /opt/ros/humble/setup.bash && source /etc/turtlebot4/setup.bash && exec python3 -B -u -')
        }
        default {throw '这个入口只提供原车登录、诊断和记录比对。实验模块请在 5 号车原车目录按 run.sh 的说明选择。'}
    }
    if ($LASTEXITCODE -ne 0) {exit $LASTEXITCODE}
} finally {
    $OutputEncoding=$oldEncoding
    [Console]::OutputEncoding=$oldOutput
}
