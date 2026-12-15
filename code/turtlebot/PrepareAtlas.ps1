param(
    [Parameter(Mandatory=$true)][string]$AtlasAddress,
    [string]$AtlasIdentityFile='',
    [switch]$Install,
    [string]$VendorZip=''
)
$ErrorActionPreference='Stop'
$parsed=$null
if($AtlasAddress -notmatch '^([0-9]{1,3}[.]){3}[0-9]{1,3}$' -or -not [System.Net.IPAddress]::TryParse($AtlasAddress,[ref]$parsed)){
    throw '请输入 Atlas 当前的四段 IPv4 地址'
}
if($VendorZip -and (!$Install -or !(Test-Path -LiteralPath $VendorZip -PathType Leaf))){
    throw '请用 -Install -VendorZip 指定已下载的华为样例 ZIP 文件'
}
$atlas="HwHiAiUser@$AtlasAddress"
$opts=@('-o','ConnectTimeout=8','-o','StrictHostKeyChecking=yes')
if($AtlasIdentityFile){$opts+=@('-o','IdentitiesOnly=yes','-i',$AtlasIdentityFile)}
$source=Join-Path $PSScriptRoot 'Atlas'
& ssh @opts $atlas 'install -d -m 700 ~/tb4_atlas'
if($LASTEXITCODE -ne 0){throw 'Atlas 登录或目录检查失败，请先核对地址和 SSH 指纹'}
& scp @opts (Join-Path $source 'atlas_env.sh') (Join-Path $source 'prepare_atlas.sh') (Join-Path $source 'install_atlas_sample.py') "${atlas}:tb4_atlas/"
if($LASTEXITCODE -ne 0){throw 'Atlas 检查工具上传失败'}
$mode='--check'
if($Install){$mode='--install'}
$remote="bash ~/tb4_atlas/prepare_atlas.sh $mode"
if($VendorZip){
    & scp @opts (Resolve-Path -LiteralPath $VendorZip).Path "${atlas}:tb4_atlas/yolo_acl_sample.zip"
    if($LASTEXITCODE -ne 0){throw '华为样例 ZIP 上传失败'}
    $remote+=' ~/tb4_atlas/yolo_acl_sample.zip'
}
& ssh @opts -t $atlas $remote
if($LASTEXITCODE -ne 0){throw 'Atlas 尚未就绪，按第二十一章对应提示处理'}
