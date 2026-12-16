param([Parameter(Mandatory=$true)][ValidatePattern('^[a-zA-Z0-9_.:-]+$')][string]$RobotAddress,[ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$RobotUser='ubuntu',[switch]$Install)
$ErrorActionPreference='Stop'
$target="$RobotUser@$RobotAddress"
if (-not (Get-Command ssh -ErrorAction SilentlyContinue)) {throw '没有Windows OpenSSH客户端，请先按手册安装。'}
Write-Host '连接的是你刚刚通过网线或路由器确认的小车。首次指纹请核对，不自动跳过校验。'
& ssh $target 'mkdir -p ~/tb4_start'
if ($LASTEXITCODE -ne 0) {throw 'SSH登录失败，尚未部署。'}
& scp -r "$PSScriptRoot/robot/." "${target}:~/tb4_start/"
if ($LASTEXITCODE -ne 0) {throw '文件上传失败。'}
$command='bash ~/tb4_start/prepare.sh'
if ($Install) {$command+=' --install'}
& ssh -t $target $command
if ($LASTEXITCODE -ne 0) {throw '准备未完成，请按终端错误处理。'}
Write-Host '部署完成。重新SSH登录后，运行 bash ~/tb4_start/run.sh doctor --repair'
