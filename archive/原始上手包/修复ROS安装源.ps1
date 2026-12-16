param([Parameter(Mandatory=$true)][ValidatePattern('^[a-zA-Z0-9_.:-]+$')][string]$RobotAddress)
$ErrorActionPreference='Stop'
$target="ubuntu@$RobotAddress"
& ssh $target 'mkdir -p ~/tb4_start'
if($LASTEXITCODE -ne 0){throw 'SSH连接失败'}
foreach($name in @('fix_ros_apt.sh','ros2-apt-source-jammy.deb')){
 & scp "$PSScriptRoot/robot/$name" "${target}:~/tb4_start/"
 if($LASTEXITCODE -ne 0){throw '修复文件上传失败'}
}
& ssh -t $target 'sudo bash ~/tb4_start/fix_ros_apt.sh'
if($LASTEXITCODE -ne 0){throw '源修复未完成，请保留错误输出；不要继续用旧索引安装'}
Write-Host '源修复完成。请重新运行部署到小车.ps1并加-Install。'
