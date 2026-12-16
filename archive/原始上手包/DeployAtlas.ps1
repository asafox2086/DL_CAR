param(
    [Parameter(Mandatory=$true)][string]$RobotAddress,
    [Parameter(Mandatory=$true)][string]$AtlasAddress,
    [string]$AtlasIdentityFile=''
)
$ErrorActionPreference='Stop'
foreach($address in @($RobotAddress,$AtlasAddress)){
    $parsed=$null
    if($address -notmatch '^([0-9]{1,3}[.]){3}[0-9]{1,3}$' -or -not [System.Net.IPAddress]::TryParse($address,[ref]$parsed)){
        throw "请输入四段 IPv4 地址：$address"
    }
}
$opts=@('-o','ConnectTimeout=8','-o','StrictHostKeyChecking=yes')
$atlasOpts=@($opts)
if($AtlasIdentityFile){$atlasOpts+=@('-o','IdentitiesOnly=yes','-i',$AtlasIdentityFile)}
$atlas="HwHiAiUser@$AtlasAddress"
$robot="ubuntu@$RobotAddress"
$source=Join-Path $PSScriptRoot 'Atlas'
Write-Host '检查 Atlas 登录及板载 YOLO 模型'
& ssh @atlasOpts $atlas 'install -d -m 700 ~/tb4_atlas ~/.config/tb4-atlas'
if($LASTEXITCODE -ne 0){throw 'Atlas 登录失败，请核对当前地址和账号'}
& scp @atlasOpts (Join-Path $source 'atlas_detector.py') (Join-Path $source 'start_atlas.sh') (Join-Path $source 'atlas_env.sh') (Join-Path $source 'prepare_atlas.sh') "${atlas}:tb4_atlas/"
if($LASTEXITCODE -ne 0){throw 'Atlas 文件上传失败'}
& ssh @atlasOpts $atlas 'bash ~/tb4_atlas/prepare_atlas.sh --deploy-check'
if($LASTEXITCODE -ne 0){throw 'Atlas 模型或环境不完整，请先按手册运行 PrepareAtlas.ps1'}
$token=(& ssh @atlasOpts $atlas 'umask 077 && (test -s ~/.config/tb4-atlas/token || python3 -c "import secrets; print(secrets.token_hex(32))" > ~/.config/tb4-atlas/token) && cat ~/.config/tb4-atlas/token' | Out-String).Trim()
if($LASTEXITCODE -ne 0 -or $token -cnotmatch '^[0-9a-f]{64}$'){throw 'Atlas 无法生成有效的访问令牌'}
try {
    $token | & ssh @opts $robot "umask 077 && mkdir -p ~/.config/tb4-atlas && tr -d '\r\n' > ~/.config/tb4-atlas/$AtlasAddress.token"
    if($LASTEXITCODE -ne 0){throw '小车登录失败，或无法写入识别连接配置'}
} finally {
    $token=$null
}
& ssh @atlasOpts $atlas "bash ~/tb4_atlas/start_atlas.sh $AtlasAddress"
if($LASTEXITCODE -ne 0){throw '未通过 Atlas 健康检查'}
& ssh @opts $robot "curl --noproxy '*' -fsS --max-time 5 http://${AtlasAddress}:8765/health"
if($LASTEXITCODE -ne 0){throw 'Atlas 已启动，小车暂不能访问推理端口'}
Write-Host '部署完成。下一步启动 AtlasStart 并运行 AtlasCheck，确认实时识别返回。'
