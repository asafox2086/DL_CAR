param(
    [Parameter(Mandatory=$true)]
    [ValidatePattern('^[a-zA-Z0-9_.:-]+$')]
    [string]$RobotAddress
)
$ErrorActionPreference='Stop'
$keyDirectory=Join-Path $env:USERPROFILE '.ssh'
$key=Join-Path $keyDirectory 'id_ed25519_tb4_start'
$pending=Join-Path $keyDirectory 'id_ed25519_tb4_start_recovery'
$target="ubuntu@$RobotAddress"
New-Item -ItemType Directory -Force $keyDirectory | Out-Null
Write-Host '此修复会建立一把不设口令的新密钥，供键盘工具直接使用。请妥善保护本机账户，勿分享私钥。'
Write-Host '原密钥在新密钥登录成功后才会备份、更换。全程不需要旧密钥口令。'
if(-not (Test-Path -LiteralPath $pending)){
    if(Test-Path -LiteralPath "$pending.pub"){throw '恢复公钥存在但私钥缺失；为避免覆盖，请先检查 .ssh 中的 recovery 文件。'}
    $generator=New-Object System.Diagnostics.ProcessStartInfo
    $generator.FileName=(Get-Command ssh-keygen -ErrorAction Stop).Source
    $generator.Arguments='-q -t ed25519 -N "" -C tb4-recovery -f "'+$pending+'"'
    $generator.UseShellExecute=$false
    $process=[System.Diagnostics.Process]::Start($generator)
    $process.WaitForExit()
    if($process.ExitCode -ne 0){throw '新密钥创建失败，原密钥未更换。'}
}
if(-not (Test-Path -LiteralPath "$pending.pub")){throw '恢复密钥文件不完整，原密钥未更换。'}
$options=@('-o','ConnectTimeout=8','-o','PubkeyAuthentication=no','-o','PreferredAuthentications=password,keyboard-interactive')
Write-Host '第一步：上传新公钥。下面 password 提示请输入小车 ubuntu 的登录密码。'
& scp @options "$pending.pub" "${target}:~/.tb4_recovery_key.pub"
if($LASTEXITCODE -ne 0){throw '公钥未上传。请核对网络和小车密码，原密钥未更换；可重试本脚本。'}
Write-Host '第二步：登记新公钥。请再次输入同一个小车登录密码。'
$register='set -e; umask 077; mkdir -p ~/.ssh; chmod 700 ~/.ssh; touch ~/.ssh/authorized_keys; chmod 600 ~/.ssh/authorized_keys; if grep -qxF -f ~/.tb4_recovery_key.pub ~/.ssh/authorized_keys; then :; else test $? -eq 1; printf ''\n'' >> ~/.ssh/authorized_keys; cat ~/.tb4_recovery_key.pub >> ~/.ssh/authorized_keys; fi'
& ssh @options $target $register
if($LASTEXITCODE -ne 0){throw '公钥登记失败，原密钥未更换；可重试本脚本。'}
& ssh -i $pending -o BatchMode=yes -o IdentitiesOnly=yes -o PreferredAuthentications=publickey -o ConnectTimeout=8 $target 'echo SSH_KEY_OK'
if($LASTEXITCODE -ne 0){throw '新密钥验证未通过，原密钥未更换。请保留上方错误信息。'}
if(Test-Path -LiteralPath $key){
    $same=(Get-FileHash -LiteralPath $key).Hash -eq (Get-FileHash -LiteralPath $pending).Hash
    if(-not $same){
        $backup=$key+'.backup_'+(Get-Date -Format 'yyyyMMdd_HHmmss_fff')
        Copy-Item -LiteralPath $key -Destination $backup -ErrorAction Stop
        if(Test-Path -LiteralPath "$key.pub"){Copy-Item -LiteralPath "$key.pub" -Destination "$backup.pub" -ErrorAction Stop}
        Write-Host "旧密钥已备份：$backup"
    }
}
Copy-Item -LiteralPath $pending -Destination $key -Force
Copy-Item -LiteralPath "$pending.pub" -Destination "$key.pub" -Force
& ssh -i $key -o BatchMode=yes -o IdentitiesOnly=yes -o ConnectTimeout=8 $target 'echo SSH_KEY_OK'
if($LASTEXITCODE -ne 0){throw '标准路径验证失败。恢复密钥和旧备份均保留，请勿删文件。'}
Write-Host '修复完成！现在可直接运行机械臂或底盘键盘工具，无需 ssh-add 或旧口令。'
Write-Host '其他小车仍需各登记一次这把新公钥；旧密钥备份不删除。'
