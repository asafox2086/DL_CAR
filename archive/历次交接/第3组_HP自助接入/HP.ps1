param([switch]$CheckOnly)
$ErrorActionPreference='Stop'
$car='192.168.1.109'
$dest="ubuntu@$car"
$dir=Join-Path $env:USERPROFILE '.ssh'
$key=Join-Path $dir 'id_ed25519_tb4_start'
$known=Join-Path $dir 'known_hosts'
$pin=Join-Path $PSScriptRoot 'robot_host.pub'
$blob='AAAAC3NzaC1lZDI1NTE5AAAAIKbQhPMvwOBVJ7w7PeBOiNkok7cSCJ4jlOd0EaoamNJN'
$hostLine="$car ssh-ed25519 $blob"
if([IO.File]::ReadAllText($pin).Trim() -cne $hostLine){throw '随包主机公钥与登记值不符。'}
foreach($tool in 'ssh.exe','ssh-keygen.exe'){[void](Get-Command $tool -CommandType Application)}
$opts=@('-F','none','-o','ConnectTimeout=7','-o','ConnectionAttempts=1','-o','HostKeyAlgorithms=ssh-ed25519','-o','StrictHostKeyChecking=yes','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','IdentitiesOnly=yes')
$mac='e4:5f:01:cf:19:d6'
$probe='grep -Fxq '+$mac+' /sys/class/net/wlan0/address && echo GROUP3_SSH_OK'
$pubOptions=@('-i',$key,'-o','BatchMode=yes','-o','PreferredAuthentications=publickey')
if($CheckOnly){
    if(!(Test-Path -LiteralPath $key -PathType Leaf)){throw '此用户还没有本机小车密钥。'}
    & ssh.exe @opts @pubOptions $dest $probe
    if($LASTEXITCODE -ne 0){throw '只读登录检查失败。请确认主机记录、密钥和 ssh-agent。'}
    exit 0
}
New-Item -ItemType Directory -Force -Path $dir|Out-Null
$existing=@()
if(Test-Path -LiteralPath $known){
    $existing=@(& ssh-keygen.exe -F $car -f $known|Where-Object {$_ -match '\s+ssh-ed25519\s+'})
    if($LASTEXITCODE -gt 1){throw '读取 known_hosts 失败。'}
    foreach($entry in $existing){
        if(($entry -split '\s+')[2] -cne $blob){throw '本机已有不同主机记录，停止。请向实验室核实设备。'}
    }
}
if($existing.Count -eq 0){
    [IO.File]::AppendAllText($known,[Environment]::NewLine+$hostLine+[Environment]::NewLine,[Text.Encoding]::ASCII)
}
$fresh=!(Test-Path -LiteralPath $key)
if($fresh){
    if(Test-Path -LiteralPath "$key.pub"){throw '已存在同名公钥，请先检查其对应私钥。'}
    Write-Host '正在 HP 本地创建小车专用密钥。Enter passphrase 是设置本机密钥口令。设置后需用 ssh-agent 加载。'
    & ssh-keygen.exe -t ed25519 -C group3-HP -f $key
    if($LASTEXITCODE -ne 0){throw '生成密钥失败。'}
}
if(!(Test-Path -LiteralPath "$key.pub" -PathType Leaf)){throw '已有私钥但缺少对应 .pub 文件，已保留原文件。'}
$line=[IO.File]::ReadAllText("$key.pub").Trim()
if($line -cnotmatch '^ssh-ed25519 (AAAAC3NzaC1lZDI1NTE5AAAAI[A-Za-z0-9+/]{43})(?: [^\r\n]*)?$'){throw '本机公钥格式不匹配。'}
$pub=$Matches[1]
if($pub -ceq $blob){throw '不能将主机公钥用作登录公钥。'}
if(!$fresh){
Write-Host '先检查已有的密钥授权。首次出现 Permission denied 后将进入小车密码登记。'
& ssh.exe @opts @pubOptions $dest $probe
$rc=$LASTEXITCODE
if($rc -eq 0){exit 0}
if($rc -ne 255){throw '无线网卡身份不符，停止。'}
}
$register='set -eu; grep -Fxq e4:5f:01:cf:19:d6 /sys/class/net/wlan0/address; test -f "$HOME/tb4_start/identity.json"; umask 077; mkdir -p "$HOME/.ssh"; f="$HOME/.ssh/authorized_keys"; test ! -L "$f"; exec 9>>"$f"; flock -x 9; if grep -Fq -- "ssh-ed25519 HPBLOB" "$f"; then echo KEY_ALREADY_PRESENT; else test $? -eq 1; printf "\n%s\n" "ssh-ed25519 HPBLOB group3-HP" >&9; echo KEY_ADDED; fi'
$register=$register.Replace('HPBLOB',$pub)
$payload=[Convert]::ToBase64String([Text.Encoding]::ASCII.GetBytes($register))
Write-Host '请在本机 SSH 密码提示中输入小车 ubuntu 账号密码。输入时无回显，仅在第 3 组小车登记本机公钥。'
& ssh.exe @opts -o PubkeyAuthentication=no -o PreferredAuthentications=password -o NumberOfPasswordPrompts=1 $dest "echo $payload | base64 -d | sh -e"
if($LASTEXITCODE -ne 0){throw '登记未完成。请检查网络、设备身份或向授课方领取有效的小车登录密码。'}
& ssh.exe @opts @pubOptions $dest $probe
if($LASTEXITCODE -ne 0){
    Write-Host '若设置了本机密钥口令，请在已开启 OpenSSH Authentication Agent 的本机运行以下命令后双击检查。'
    Write-Host ('ssh-add "'+$key+'"')
    throw '公钥已提交，密钥登录待验证。'
}
