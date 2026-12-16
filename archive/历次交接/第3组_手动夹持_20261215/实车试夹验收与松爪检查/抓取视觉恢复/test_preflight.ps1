$ErrorActionPreference='Stop'
$entry=Join-Path $PSScriptRoot 'run_modules.ps1'
# Mock both console and transport. Any motion dispatch fails the test.
$global:mockcommands=@()
$global:mockprompts=0
function ssh {
    $global:mockcommands+=@($args[-1])
    if($args[-1] -cne 'bash ~/tb4_start/run.sh bottle-pick-prepare'){throw 'unexpected dispatch'}
    $global:LASTEXITCODE=$global:mockstatus
}
function Read-Host {
    $global:mockprompts++
    return 'cancel'
}
foreach($global:mockstatus in 2,255,0){
    $global:mockcommands=@()
    $global:mockprompts=0
    try { & $entry -Module BottlePick -RobotAddress '192.168.1.109' }
    catch { if($global:mockstatus -ne 0 -or $_.Exception.Message -cne '已取消'){throw} }
    if($global:mockcommands.Count -ne 1 -or $global:mockprompts -ne [int]($global:mockstatus -eq 0)){throw 'wrong preflight order'}
    if($global:mockstatus -and $LASTEXITCODE -ne $global:mockstatus){throw 'wrong exit code'}
    "OK preflight $global:mockstatus"
}