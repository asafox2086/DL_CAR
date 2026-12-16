param(
    [ValidateSet('Menu','ArmHomePlan','ArmTeach','ArmSetup','ArmHome','ArmHomeInstall','ArmCheck','Arm','ArmWide','Web','Slam','ExploreCheck','Explore','SaveMap','DownloadMap','AtlasCheck','AtlasStart','BottleLocate','Bottle3D','BottlePickCheck','BottlePick','BottleGuide','BottleTeach','BottleApproach','ArmUnfoldCheck','ArmUnfold','RgbdNear','RgbdCheck','ArmHomeCheck','ArmHomeStatus','MissionZones','MissionTeach','MissionCheck','MissionTrial','MissionRun','MissionReport','ArmRouteCheck','ArmRouteRecord','Group3Check','ArmReturnGuide','MissionExport')]
    [string]$Module='Menu',
    [string]$RobotAddress='',
    [string]$AtlasAddress='',
    [ValidateSet('jaw-open','jaw-closed','hover','step','seal')]
    [string]$BottleStage,
    [switch]$RecordVideo,
    [switch]$NearView
)
$ErrorActionPreference='Stop'
if($Module -eq 'Menu'){
    Write-Host '1 机械臂检测（不动）'
    Write-Host '2 机械臂连续键控（按住移动、松键停）'
    Write-Host '3 启动车载网页'
    Write-Host '4 启动 SLAM 建图'
    Write-Host '5 保存实时地图'
    Write-Host '6 下载最后保存的地图'
    Write-Host '7 检查 Atlas 识别数据'
    Write-Host '8 启动现有 Atlas 识别桥'
    Write-Host '9 从收拢位展开机械臂（已标定车）'
    Write-Host '10 切换近距深度并验证'
    Write-Host '11 展开前只读检查'
    Write-Host '12 检查 RGB 与深度实时数据'
    Write-Host '13 查看机械臂开机归位状态'
    Write-Host '14 只读检查开机归位条件'
    Write-Host '15 本车已验收范围内连续键控（空爪）'
    Write-Host '16 自主建图前检查（不动，先开 SLAM）'
    Write-Host '17 小范围自主建图并保存（车会移动）'
    Write-Host '18 检查瓶子三维定位（不动，先开 Atlas 和深度）'
    Write-Host '19 自动靠近瓶子（车会移动，机械臂保持收拢）'
    Write-Host '20 新车首次机械臂配置与小步验收'
    Write-Host '21 立即归位'
    Write-Host '22 安装开机归位'
    Write-Host '23 新车首次路径示教（空臂，由现场人员按键）'
    Write-Host '24 瓶身三维定位（只读，严格深度）'
    Write-Host '25 检查本车定点抓取（只读）'
    Write-Host '26 本车已验收定点抓取（机械臂会动）'
    Write-Host '27 新车首次抓取引导（分步点动、记录和试夹）'
    Write-Host '28 设置巡航和投放区域（只读地图选区）'
    Write-Host '29 记录本车空爪展开及折回路径'
    Write-Host '30 巡航抓取投放预检（小车不动）'
    Write-Host '31 首次监督验收巡航抓取投放'
    Write-Host '32 一键巡航抓取投放（本车验收后）'
    Write-Host '33 下载最近的巡航抓取投放报告（不动）'
    Write-Host '34 归位起点比对（只读）'
    Write-Host '35 记录现场键控路径（第 3 组）'
    $items=@{'1'='ArmCheck';'2'='Arm';'3'='Web';'4'='Slam';'5'='SaveMap';'6'='DownloadMap';'7'='AtlasCheck';'8'='AtlasStart';'9'='ArmUnfold';'10'='RgbdNear';'11'='ArmUnfoldCheck';'12'='RgbdCheck';'13'='ArmHomeStatus';'14'='ArmHomeCheck';'15'='ArmWide';'16'='ExploreCheck';'17'='Explore';'18'='BottleLocate';'19'='BottleApproach';'20'='ArmSetup';'21'='ArmHome';'22'='ArmHomeInstall';'23'='ArmTeach';'24'='Bottle3D';'25'='BottlePickCheck';'26'='BottlePick';'27'='BottleGuide'}
    $items['28']='MissionZones'
    $items['29']='MissionTeach'
    $items['30']='MissionCheck'
    $items['31']='MissionTrial'
    $items['32']='MissionRun'
    $items['33']='MissionReport'
    $items['34']='ArmRouteCheck'
    $items['35']='ArmRouteRecord'
    Write-Host '36 第 3 组整套实验预检（只读）'
    Write-Host '37 第 3 组辅助归位（人工选择路径，夹爪保持）'
    $items['36']='Group3Check'
    $items['37']='ArmReturnGuide'
    Write-Host '38 下载最近的第 3 组任务实拍和报告并导出 MP4'
    $items['38']='MissionExport'
    $Module=$items[(Read-Host '输入编号')]
    if(!$Module){throw '模块编号有误'}
}
if(!$RobotAddress){$RobotAddress=Read-Host '输入小车当前的无线 IPv4 地址'}
$ip=$null
if($RobotAddress -notmatch '^(\d{1,3}\.){3}\d{1,3}$' -or -not [System.Net.IPAddress]::TryParse($RobotAddress,[ref]$ip)){
    throw '请输入形如 192.168.1.106 的 IPv4 地址'
}
$target="ubuntu@$RobotAddress"
$cmd=@{ArmCheck='arm-check';Arm='arm';Web='dashboard';Slam='slam';SaveMap='save-map';AtlasCheck='atlas-check';AtlasStart='atlas-start';ArmUnfoldCheck='arm-unfold-check';ArmUnfold='arm-unfold';RgbdNear='rgbd-near';RgbdCheck='rgbd-check'}
$cmd.ArmRouteCheck='arm-route-check'
$cmd.Group3Check='group3-check'
if($Module -in @('Group3Check','ArmReturnGuide') -and $RobotAddress -ne '192.168.1.109'){throw '请使用第 3 组的登记车辆地址。'}
$cmd.ArmHomePlan='arm-home-plan'
$cmd.ArmHomeCheck='arm-home-check'
$cmd.ArmHomeStatus='arm-home-status'
$cmd.ArmWide='arm-wide'
$cmd.ArmSetup='arm-setup'
$cmd.ArmHome='arm-home'
$cmd.ArmHomeInstall='arm-home-install'
$cmd.ExploreCheck='explore-check'
$cmd.Explore='explore'
$cmd.BottleLocate='bottle-locate'
$cmd.Bottle3D='bottle-3d'
$cmd.BottlePickCheck='bottle-pick-check'
$cmd.BottlePick='bottle-pick'
$cmd.BottleGuide='bottle-guide'
$cmd.BottleApproach='bottle-approach'
$cmd.MissionZones='mission-zones'
$cmd.MissionTeach='mission-teach'
$cmd.MissionCheck='mission-check'
$cmd.MissionTrial='mission-trial'
$cmd.MissionRun='mission-run'
$options=@('-o','ConnectTimeout=8','-o','StrictHostKeyChecking=yes')
if($RobotAddress -eq '192.168.1.109'){
    $atlasRobotKey=Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
    if(Test-Path -LiteralPath $atlasRobotKey){$options+=@('-i',$atlasRobotKey,'-o','IdentitiesOnly=yes','-o','BatchMode=yes')}
}
if($RecordVideo){
    if($RobotAddress -ne '192.168.1.109' -or $Module -notin @('MissionTrial','MissionRun')){throw '录像开关仅用于第 3 组 MissionTrial 或 MissionRun。'}
    $cmd[$Module]+='-video'
    Write-Host '本轮将采集车载相机画面及任务时间戳，保存至车端 reports。任务验收仍以实际观察和投放记录为准。'
}
if($Module -eq 'MissionExport'){
    if($RobotAddress -ne '192.168.1.109'){throw '此入口仅适用于第 3 组。'}
    $pythonExe=Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
    if(!(Test-Path -LiteralPath $pythonExe)){$pythonExe=(Get-Command python.exe -CommandType Application | Select-Object -First 1).Source}
    & $pythonExe (Join-Path $PSScriptRoot 'mission_export.py') --fetch latest
    if($LASTEXITCODE -ne 0){throw '请核对本轮报告和录像状态。'}
    exit 0
}
if($Module -eq 'MissionReport'){
    $reportName=& ssh @options $target 'cd ~/tb4_start/reports && ls -1t mission_*.json 2>/dev/null | head -n 1'
    if($LASTEXITCODE -ne 0){throw '读取车端报告目录失败，请检查 SSH 连接和车端部署。'}
    if(!$reportName){throw '车端还没有任务报告。更新车端程序后，先运行 MissionTrial 或 MissionRun。'}
    if($reportName -isnot [string] -or $reportName -cnotmatch '\Amission_\d{8}T\d{12}Z\.json\z'){
        throw '车端返回的报告文件名有误。'
    }
    $folder=Join-Path ([Environment]::GetFolderPath('Desktop')) "小车\任务报告\$RobotAddress"
    New-Item -Path $folder -ItemType Directory -Force | Out-Null
    $destination=Join-Path $folder $reportName
    $pending=Join-Path $folder ([Guid]::NewGuid().ToString()+'.tmp')
    try {
        & scp @options "${target}:tb4_start/reports/$reportName" $pending
        if($LASTEXITCODE -ne 0){throw '任务报告下载失败。'}
        $report=Get-Content -LiteralPath $pending -Encoding UTF8 -Raw | ConvertFrom-Json
        if($report.schema -ne 1 -or $report.mode -notin @('trial','run')){
            throw '车端报告格式有误。'
        }
        Move-Item -LiteralPath $pending -Destination $destination -Force
        Write-Host "任务报告已下载到 $destination"
        Write-Host "模式 $($report.mode)，状态 $($report.status)，最近阶段 $($report.last_phase)"
        if($report.reason){Write-Host "原因 $($report.reason)"}
    } finally {
        if(Test-Path -LiteralPath $pending){Remove-Item -LiteralPath $pending}
    }
    exit 0
}
if($Module -eq 'BottleTeach'){
    if(!$BottleStage){throw '请用 -BottleStage 指定 jaw-open、jaw-closed、hover、step 或 seal'}
    if($BottleStage -eq 'seal'){
        Write-Host '仅在现场验证同一路径能空爪进爪、持瓶抬升、放稳并回到开爪高位后保存。'
        if((Read-Host '现场已验收后输入 VERIFIED') -cne 'VERIFIED'){throw '尚未保存标定'}
    }
    & ssh @options -t $target "bash ~/tb4_start/run.sh bottle-teach $BottleStage"
    if($LASTEXITCODE -ne 0){throw '示教记录未完成，请看车端原因'}
    exit 0
}
if($Module -eq 'BottlePick'){
    if($RobotAddress -eq '192.168.1.109'){
        Write-Host '【抓取准备】核对实时画面、三帧定位和开爪高位。相机断流时自动恢复一次。'
        & ssh @options $target "bash ~/tb4_start/run.sh bottle-pick-prepare"
        $prepareExit=$LASTEXITCODE
        if($prepareExit -ne 0){
            if($prepareExit -eq 255){Write-Host '【停止】小车 SSH 连接中断，请检查网络。'}
            exit $prepareExit
        }
    }
    Write-Host '确认底盘静止、夹爪为空、机械臂位于本车已验收的开爪高位，瓶子在示教范围。退出其他控制，移开手，全程观察。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
}
$atlasRecordSince=$null
if($Module -eq 'BottleGuide'){
    if($RobotAddress -eq '192.168.1.109'){
        Write-Host '【连接】正在核对第 3 组小车和 SSH 服务。'
        $probe='cd ~/tb4_start && grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address && test -c /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0'
        & ssh @options -o ConnectionAttempts=3 -T $target $probe
        $probeExit=$LASTEXITCODE
        if($probeExit -ne 0){
            if($probeExit -eq 255){Write-Host '【停止】SSH 未接通。小车重启时请等系统和无线网络恢复，再运行原命令。'}
            else{Write-Host '【停止】车身或机械臂串口与本组登记信息不符。'}
            exit $probeExit
        }
        Write-Host '【连接通过】若车载电脑刚重启，确认夹爪空载张开且在原高位后，可先输入 recheck 核对验收路径。'
        $recStatus=@(& ssh @options -T $target "cd ~/tb4_start && sha256sum atlas_trial_ready.sh | grep -q '^809b9c9b867bc2893f02b1fcf54b7b6c966bd00b3a1e9839a238aac1a813cca8 ' && bash atlas_trial_ready.sh")
        if($LASTEXITCODE -eq 0 -and $recStatus.Count -gt 0 -and $recStatus[-1] -match '^\d{8}_\d{6}_\d{6}$'){
            $atlasRecordSince=$recStatus[-1]
            if($recStatus -contains 'NO_BRIDGE'){Write-Warning 'Atlas 识别桥未运行。录像需要先启动本组 AtlasStart -NearView。'}
            Write-Host '【Atlas 录像】示教期间记录识别结果和匹配原图，输入 q 退出后自动导出到 AtlasTrial。'
        }else{Write-Warning '车端录制器未就绪，本次可能没有录像。'}
    }
    Write-Host '停稳底盘，保持空爪，退出其他控制。全程观察机械臂与车壳、相机、雷达和线缆的间隙。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
}
if($Module -in @('MissionTeach','MissionTrial','MissionRun')){
    Write-Host '只在现场监督下使用。确认空爪、现场净空、供电正常、无拖地线缆，已退出其他底盘和机械臂控制。按 Ctrl+C 停止。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
}
if($Module -eq 'Explore'){
    Write-Host '保持 SLAM 运行。小车需离座，机械臂断电收拢，无拖地线缆。退出其他控制，确认以车为中心 1.4 米内可安全行驶，并在旁观察。按 Ctrl+C 停车。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
}
if($Module -eq 'BottleApproach'){
    Write-Host '先启动 AtlasStart 和 RGB-D，确认车前只放一个直立瓶子。小车离座，机械臂收拢固定，无拖地线缆，退出其他控制窗口。净空并移开手后输入 GO。按 Ctrl+C 停车。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
}
if($Module -in @('ArmSetup','ArmHome','ArmHomeInstall')){
    Write-Host '保持底盘静止。夹爪为空，机械臂周围清空，停掉键盘底盘和其他机械臂程序。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
}
if($Module -in @('Arm','ArmWide','ArmTeach','ArmRouteRecord','ArmReturnGuide')){
    if($Module -eq 'ArmReturnGuide'){Write-Host '仅供现场监督选择路径。沿已核实的净空方向控制 11 至 14 号，15 号保持。此模式会记录轨迹。'}
    if($Module -eq 'ArmRouteRecord'){Write-Host '仅限现场监督示教，五轴须已稳定保持。按 Q 保存实测轨迹供核验。'}
    Write-Host '请离座并停车，夹爪保持空载。清空机械臂上下和四周，移开手，再退出其他控制窗口。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
    $keyPython=Get-Command python.exe -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty Source
    $localPython=Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
    if((!$keyPython -or $keyPython -like '*\Microsoft\WindowsApps\python.exe') -and (Test-Path -LiteralPath $localPython)){$keyPython=$localPython}
    if(!$keyPython){throw '请先按手册安装 Python'}
    $armOptions=@()
    if($Module -eq 'ArmRouteRecord'){$armOptions+= '--record-route'}
    if($Module -eq 'ArmReturnGuide'){$armOptions+= '--return-guide'}
    if($Module -eq 'ArmTeach'){$armOptions+= '--teach'}
    & $keyPython (Join-Path $PSScriptRoot 'arm_wide_keys.py') $RobotAddress @armOptions
    $wideExit=$LASTEXITCODE
    if($wideExit -ne 0){throw "连续键控已结束（退出码 $wideExit）。请看上方输出。"}
    exit 0
}
if($Module -eq 'ArmUnfold'){
    Write-Host '保持底盘静止，夹爪空载，确认肩、肘、腕上方和两侧有净空，手移开。保持全程现场观察。'
    if((Read-Host '确认后输入 GO') -cne 'GO'){throw '已取消'}
}
if($Module -eq 'DownloadMap'){
    $stamp=& ssh @options $target 'cat ~/tb4_start/maps/latest_saved.txt'
    if($LASTEXITCODE -ne 0 -or $stamp -notmatch '^\d{8}_\d{6}$'){throw '没有有效的最新地图。请先保存。'}
    $desktop=[Environment]::GetFolderPath('Desktop')
    $folder=Join-Path $desktop "小车\地图存档\$RobotAddress"
    New-Item -Path $folder -ItemType Directory -Force | Out-Null
    & scp @options -r "${target}:~/tb4_start/maps/$stamp" $folder
    if($LASTEXITCODE -ne 0){throw '地图下载失败'}
    foreach($file in @('map.yaml','map.pgm')){
        if(!(Test-Path -LiteralPath (Join-Path $folder "$stamp/$file"))){throw "缺少 $file"}
    }
    Write-Host "地图已下载到 $folder\$stamp"
    exit 0
}
if($Module -eq 'AtlasStart'){
    if(!$AtlasAddress){$AtlasAddress=Read-Host '输入已确认的 Atlas 板卡 IPv4 地址'}
    $atlasIp=$null
    if($AtlasAddress -notmatch '^(\d{1,3}\.){3}\d{1,3}$' -or -not [System.Net.IPAddress]::TryParse($AtlasAddress,[ref]$atlasIp)){throw 'Atlas 地址格式有误'}
    Write-Host "小车相机画面将发送至你指定的 Atlas $AtlasAddress ，请保持本窗口打开。"
    if($AtlasAddress -eq '10.254.30.107'){
        $viewArg = ''
        if($NearView){$viewArg = ' --near-view'}
        & ssh @options -tt $target "bash ~/tb4_start/run.sh atlas-start 10.254.30.107$viewArg"
        if($LASTEXITCODE -in @(-1,130,-1073741510,3221225786)){Write-Host '直连识别已中断。'; exit 130}
        if($LASTEXITCODE -ne 0){throw "Atlas 直连已退出，退出码 $LASTEXITCODE"}
        exit 0
    }
    & ssh @options -t $target "bash ~/tb4_start/run.sh atlas-start $AtlasAddress"
    if($LASTEXITCODE -ne 0){throw 'Atlas 识别桥未启动或异常退出'}
    exit 0
}
if($Module -eq 'Web'){Write-Host "看到网页就绪后，在浏览器打开 http://${RobotAddress}:8090/，并保持当前窗口打开。"}
if($Module -eq 'Slam'){Write-Host '本操作启动建图。需要移动时在另一窗口使用底盘键盘。完成后先保存地图再退出。'}
& ssh @options -t $target "bash ~/tb4_start/run.sh $($cmd[$Module])"
$moduleExitCode=$LASTEXITCODE
if($atlasRecordSince -and $moduleExitCode -ne 255){
    try {
        $recPython=Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
        if(!(Test-Path -LiteralPath $recPython)){$recPython=(Get-Command python.exe -CommandType Application | Select-Object -First 1).Source}
        Write-Host '【Atlas 录像】正在取回本次记录并生成 MP4。'
        & $recPython -B (Join-Path $PSScriptRoot 'atlas_trial_export.py') --since $atlasRecordSince
        if($LASTEXITCODE -ne 0){Write-Warning '本次录像导出未完成，可稍后单独运行 atlas_trial_export.py。'}
    }catch{Write-Warning "录像导出中断。$($_.Exception.Message)"}
}
if($Module -eq 'BottleGuide' -and $moduleExitCode -in @(2,255)){
    if($moduleExitCode -eq 255){Write-Host '【停止】SSH 连接失败或中断。请先核对现场状态，控制指令不会自动重发。'}
    exit $moduleExitCode
}
if($Module -in @('Web','Slam','Explore','BottleApproach','BottleLocate','MissionTeach','MissionTrial','MissionRun') -and $moduleExitCode -in @(130,-1073741510,3221225786)){
    Write-Host '窗口已结束。'
    exit 0
}
if($Module -in @('BottlePick','BottlePickCheck') -and $moduleExitCode -eq 2){exit 2}
if($moduleExitCode -ne 0){throw "模块未通过或未启动（退出码 $moduleExitCode）。请看上方小车输出。"}



