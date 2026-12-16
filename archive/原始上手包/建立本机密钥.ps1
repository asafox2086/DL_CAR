param(
    [Parameter(Mandatory=$true)]
    [ValidatePattern('^[a-zA-Z0-9_.:-]+$')]
    [string]$RobotAddress
)
$ErrorActionPreference = 'Stop'
$key = Join-Path $env:USERPROFILE '.ssh/id_ed25519_tb4_start'
$target = "ubuntu@$RobotAddress"
New-Item -ItemType Directory -Force (Split-Path $key) | Out-Null
if (-not (Test-Path -LiteralPath $key)) {
    & ssh-keygen -t ed25519 -f $key
    if ($LASTEXITCODE -ne 0) { throw '密钥创建失败。' }
}
if (-not (Test-Path -LiteralPath "$key.pub" -PathType Leaf)) {
    throw '已找到私钥，但缺少同名 .pub 公钥文件。请检查后再继续。'
}
& scp -o ConnectTimeout=8 "$key.pub" "${target}:~/tb4_start/newcomer_key.pub"
if ($LASTEXITCODE -ne 0) {
    throw "公钥未上传。请核对 $RobotAddress 是否为当前小车地址，并确认 SSH 可登录、已执行首次部署。电脑上的密钥可以继续使用。"
}
$register = 'set -e; umask 077; mkdir -p ~/.ssh; chmod 700 ~/.ssh; touch ~/.ssh/authorized_keys; chmod 600 ~/.ssh/authorized_keys; if grep -qxF -f ~/tb4_start/newcomer_key.pub ~/.ssh/authorized_keys; then :; else test $? -eq 1; printf ''\n'' >> ~/.ssh/authorized_keys; cat ~/tb4_start/newcomer_key.pub >> ~/.ssh/authorized_keys; fi'
& ssh -o ConnectTimeout=8 $target $register
if ($LASTEXITCODE -ne 0) { throw '公钥登记失败，请保留上方 SSH 的错误信息。' }
& ssh -i $key -o IdentitiesOnly=yes -o PreferredAuthentications=publickey -o ConnectTimeout=8 $target 'echo SSH_KEY_OK'
if ($LASTEXITCODE -ne 0) { throw '公钥已登记，但密钥登录验证失败。请核对私钥口令或 ssh-agent。' }
Write-Host '已验证密钥登录。设置过私钥口令时，请按手册用 ssh-agent 加载，再运行键盘工具。'
