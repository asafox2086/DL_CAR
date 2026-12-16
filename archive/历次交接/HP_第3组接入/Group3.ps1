param([Parameter(Mandatory=$true)][ValidateSet('create','register','verify')][string]$Action)
$ErrorActionPreference='Stop'
$dir=Join-Path $env:USERPROFILE '.ssh'
$key=Join-Path $dir 'id_ed25519_tb4_start'
$pub=Join-Path $PSScriptRoot 'HP_group3.pub'
$known=Join-Path $dir 'known_hosts'
$pin='192.168.1.109 ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIKbQhPMvwOBVJ7w7PeBOiNkok7cSCJ4jlOd0EaoamNJN'
$target='ubuntu@192.168.1.109'
$options=@('-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519','-o','IdentitiesOnly=yes','-o','BatchMode=yes','-o','ConnectTimeout=6','-i',$key)
function Read-GroupPublicKey([string]$FilePath){
    $line=[IO.File]::ReadAllText($FilePath).Trim()
    if($line -cnotmatch '^ssh-ed25519 (AAAAC3NzaC1lZDI1NTE5AAAAI[A-Za-z0-9+/]{43})(?: [^\r\n]*)?$'){throw '需要单行 OpenSSH Ed25519 公钥。'}
    $blob=$Matches[1]
    $decoded=[Convert]::FromBase64String($blob)
    if($decoded.Length -ne 51){throw '公钥长度有误'}
    $fp=[Convert]::ToBase64String([Security.Cryptography.SHA256]::Create().ComputeHash($decoded)).TrimEnd('=')
    Write-Host "HP 公钥指纹 SHA256:$fp"
    return "ssh-ed25519 $blob"
}
if($Action -eq 'create'){
    New-Item -ItemType Directory -Force -Path $dir | Out-Null
    if(!(Test-Path -LiteralPath $key)){
        if(Test-Path -LiteralPath "$key.pub"){throw '已有同名公钥，请保留原文件并检查对应私钥。'}
        Write-Host '请按提示为本机密钥设置保护口令。设置后使用 ssh-agent 加载密钥。'
        & ssh-keygen -t ed25519 -C 'group3-HP' -f $key
        if($LASTEXITCODE -ne 0){throw '本机密钥生成失败'}
    }
    $line=Read-GroupPublicKey "$key.pub"
    if((Test-Path -LiteralPath $pub) -and ([IO.File]::ReadAllText($pub).Trim() -cne $line)){throw '目录中已有另一把公钥，请换一个空目录解压。'}
    [IO.File]::WriteAllText($pub,$line+[Environment]::NewLine,[Text.Encoding]::ASCII)
    Write-Host "请单独发送此文件给原电脑的授权人 $pub"
    exit 0
}
if(!(Test-Path -LiteralPath $key -PathType Leaf)){throw '本机未找到小车密钥。请检查运行步骤和 Windows 用户。'}
if($Action -eq 'verify'){
    $existing=@()
    if(Test-Path -LiteralPath $known){
        $existing=@(& ssh-keygen -F 192.168.1.109 -f $known | Where-Object {$_ -match ' ssh-ed25519 '})
        if($LASTEXITCODE -gt 1){throw '读取 known_hosts 失败'}
    }
    if($existing.Count -eq 0){
        [IO.File]::AppendAllText($known,[Environment]::NewLine+$pin+[Environment]::NewLine,[Text.Encoding]::ASCII)
    }else{
        foreach($one in $existing){if(($one -split ' ')[2] -cne ($pin -split ' ')[2]){throw '主机指纹与原机记录不同，请先由老师核实。'}}
    }
    & ssh @options $target 'test "$(cat /sys/class/net/wlan0/address)" = e4:5f:01:cf:19:d6 && echo GROUP3_SSH_OK'
    if($LASTEXITCODE -ne 0){throw '连接失败，请检查公钥登记、网络和 ssh-agent 中的本机密钥。'}
    exit 0
}
$line=Read-GroupPublicKey $pub
Write-Host '仅限获准管理本车的原电脑用户。请与 HP 使用者另行核对上方公钥指纹。登记会赋予该密钥本车 ubuntu 账户的登录权限。'
if((Read-Host '核对一致且同意授权才输入 ADD') -cne 'ADD'){throw '取消授权'}
$command='set -eu; test "$(cat /sys/class/net/wlan0/address)" = e4:5f:01:cf:19:d6; test -e /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0; umask 077; mkdir -p "$HOME/.ssh"; f="$HOME/.ssh/authorized_keys"; touch "$f"; exec 9>>"$f"; flock -x 9; if grep -Fq -- "HPKEY" "$f"; then echo KEY_ALREADY_PRESENT; else test $? -eq 1; printf "\n%s\n" "HPKEY group3-HP" >&9; echo KEY_ADDED; fi'
$command=$command.Replace('HPKEY',$line)
$encoded=[Convert]::ToBase64String([Text.Encoding]::ASCII.GetBytes($command))
& ssh @options $target "echo $encoded | base64 -d | sh -e"
if($LASTEXITCODE -ne 0){throw '登记失败，请核对原机 SSH 权限及小车身份。'}
