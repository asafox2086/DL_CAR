[CmdletBinding(DefaultParameterSetName='Setup')]
param(
    [Parameter(ParameterSetName='Setup')]
    [ValidateSet('Info','Login','Enroll','Check')]
    [string]$Action = 'Info',
    [Parameter(Mandatory=$true, ParameterSetName='Module')]
    [string]$Module,
    [Parameter(ParameterSetName='Module')][switch]$NearView,
    [Parameter(ParameterSetName='Module')][switch]$RecordVideo,
    [Parameter(ParameterSetName='Module')][ValidateSet('jaw-open','jaw-closed','hover','step','seal')][string]$BottleStage
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$localFolder = Join-Path $root '.local'
$kit = Join-Path $localFolder 'turtlebot'
$python = (Get-Command python.exe -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
& $python -B (Join-Path $PSScriptRoot 'prepare_team.py') --check
if ($LASTEXITCODE -ne 0) { throw '请在仓库根目录先运行 python tools/prepare_team.py。' }
$cfg = Get-Content -LiteralPath (Join-Path $localFolder 'team.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$env:TB4_ROBOT_IP = $cfg.robot_address
$env:TB4_ATLAS_IP = $cfg.atlas_address
$env:TB4_ATLAS_USER = $cfg.atlas_user
$target = "ubuntu@$env:TB4_ROBOT_IP"
$key = Join-Path $env:USERPROFILE '.ssh\id_ed25519_tb4_start'
if ($PSCmdlet.ParameterSetName -eq 'Setup' -and $Action -eq 'Info') {
    Write-Host '当前 PowerShell 已载入 TB4_ROBOT_IP、TB4_ATLAS_IP 和 TB4_ATLAS_USER。'
    Write-Host "小车 $target    板卡 $($cfg.atlas_user)@$($cfg.atlas_address)"
    Write-Host "工具 $kit"
    return
}
foreach ($name in 'ssh.exe','scp.exe','ssh-keygen.exe') {
    [void](Get-Command $name -CommandType Application -ErrorAction Stop)
}
$knownHosts = Join-Path $env:USERPROFILE '.ssh\known_hosts'
$enroll = $PSCmdlet.ParameterSetName -eq 'Setup' -and $Action -eq 'Enroll'
$loginOnly = $PSCmdlet.ParameterSetName -eq 'Setup' -and $Action -eq 'Login'
$lines = @()
if (Test-Path -LiteralPath $knownHosts -PathType Leaf) {
    $lines = @(& ssh-keygen.exe -F $env:TB4_ROBOT_IP -f $knownHosts)
    if ($LASTEXITCODE -notin @(0,1)) { throw '无法读取本机 known_hosts。' }
}
if ($lines.Count -eq 0 -and ($enroll -or $loginOnly)) {
    # Pin the specific public key from the authenticated group kit before connecting.
    New-Item -ItemType Directory -Path (Split-Path -Parent $knownHosts) -Force | Out-Null
    $pin = "`n$($cfg.robot_address) $($cfg.robot_ed25519)`n"
    [IO.File]::AppendAllText($knownHosts, $pin, [Text.Encoding]::ASCII)
    $lines = @(& ssh-keygen.exe -F $env:TB4_ROBOT_IP -f $knownHosts)
    if ($LASTEXITCODE -ne 0) { throw '小车公钥登记失败。' }
}
if (-not $lines.Count) { throw '首次使用请运行 .\tools\team.ps1 -Action Enroll。' }
$hostKeys = @($lines | Where-Object { $_ -match '^\S+\s+ssh-ed25519\s+' } |
    ForEach-Object { ($_ -split '\s+')[2] } | Select-Object -Unique)
if ($hostKeys.Count -ne 1 -or $hostKeys[0] -cne ($cfg.robot_ed25519 -split ' ')[1]) {
    throw '本机 known_hosts 与小车登记公钥不符，请先核查设备身份和登记信息。'
}
if ($loginOnly) {
    & ssh.exe -o HostKeyAlgorithms=ssh-ed25519 -o StrictHostKeyChecking=yes -o ConnectTimeout=8 -o PreferredAuthentications=keyboard-interactive,password,publickey $target
    if ($LASTEXITCODE -ne 0) { throw '小车 SSH 登录或会话中断，请核对网络、账号和课堂登录方式。' }
    return
}
if ($enroll) {
    if (-not (Test-Path -LiteralPath $key -PathType Leaf)) {
        if (Test-Path -LiteralPath "$key.pub") { throw '已有同名公钥，请先核对本机密钥文件。' }
        & ssh-keygen.exe -t ed25519 -f $key -C 'tb4-member'
        if ($LASTEXITCODE -ne 0) { throw '密钥创建失败。' }
    }
    $public = (Get-Content -LiteralPath "$key.pub" -Raw -Encoding Ascii).Trim()
    if ($public -cnotmatch '^ssh-ed25519 ([A-Za-z0-9+/]{68})(?:\s.*)?$') { throw '本机 ED25519 公钥格式不符。' }
    $body = $Matches[1]
    $register = 'set -eu; cd ~/tb4_start; test -r run.sh; grep -Fxq MAC_VALUE /sys/class/net/wlan0/address; umask 077; cd ~; mkdir -p .ssh; chmod 700 .ssh; touch .ssh/authorized_keys; chmod 600 .ssh/authorized_keys; if grep -Fq -- KEY_VALUE .ssh/authorized_keys; then :; else test $? -eq 1; printf ''\nssh-ed25519 KEY_VALUE tb4-member\n'' >> .ssh/authorized_keys; fi'
    $register = $register.Replace('MAC_VALUE',$cfg.wlan_mac).Replace('KEY_VALUE',$body)
    $login = @('-i',$key,'-o','HostKeyAlgorithms=ssh-ed25519','-o','StrictHostKeyChecking=yes',
        '-o','IdentitiesOnly=yes','-o','ConnectTimeout=8','-o','NumberOfPasswordPrompts=1')
    & ssh.exe @login -T $target $register
    if ($LASTEXITCODE -ne 0) { throw '请核对课堂账号、车身登记和已有部署，公钥登记中断。' }
    & ssh.exe @login -o PasswordAuthentication=no -o PreferredAuthentications=publickey -T $target 'echo SSH_KEY_OK'
    if ($LASTEXITCODE -ne 0) { throw '请核对本机公私钥配对和密钥口令。' }
    Write-Host '本机密钥登录已验证。设置了密钥口令时，请先用 ssh-add 加载。下一步运行 .\tools\team.ps1 -Action Check。'
    return
}
if (-not (Test-Path -LiteralPath $key -PathType Leaf)) { throw '请先用 Enroll 登记本机公钥。' }
$opts = @('-i',$key,'-o','HostKeyAlgorithms=ssh-ed25519','-o','StrictHostKeyChecking=yes',
    '-o','BatchMode=yes','-o','IdentitiesOnly=yes','-o','ConnectTimeout=8')
$probe = "cd ~/tb4_start && grep -Fxq '$($cfg.wlan_mac)' /sys/class/net/wlan0/address && test -r run.sh && echo TB4_ID_OK"
& ssh.exe @opts -T $target $probe
if ($LASTEXITCODE -ne 0) { throw '请核对小车网络、身份、登录授权和工具目录。' }
if ($PSCmdlet.ParameterSetName -eq 'Setup') {
    $inventory = 'cd ~/tb4_start || exit 2; missing=0; for name in identity.json arm_config.json bottle_pick_draft.json bottle_pick_profile.json atlas_trial_ready.sh atlas_trial_record.py; do if test -s "$name"; then echo "FOUND $name"; else echo "MISSING $name"; missing=1; fi; done; for cmd in tmux flock curl ssh; do command -v "$cmd" || { echo "MISSING $cmd"; missing=1; }; done; bash run.sh doctor || exit 2; test $missing -eq 0'
    & ssh.exe @opts -T $target $inventory
    if ($LASTEXITCODE -ne 0) { throw '请查看 MISSING 条目或 doctor 输出，分别核对基础工具、示教配置和录像依赖。' }
    return
}
if ($NearView -and $Module -ne 'AtlasStart') { throw '仅 AtlasStart 支持 NearView。' }
$extra = @{}
if ($BottleStage) {
    if ($Module -ne 'BottleTeach') { throw '仅 BottleTeach 支持 BottleStage。' }
    $extra.BottleStage = $BottleStage
}
& (Join-Path $kit 'run_modules.ps1') @extra -RobotAddress $env:TB4_ROBOT_IP -Module $Module -AtlasAddress $env:TB4_ATLAS_IP -NearView:$NearView -RecordVideo:$RecordVideo
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
