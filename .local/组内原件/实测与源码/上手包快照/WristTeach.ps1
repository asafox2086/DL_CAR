$ErrorActionPreference='Stop'
$python=Join-Path $env:USERPROFILE '.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'
if(!(Test-Path -LiteralPath $python)){$python=(Get-Command python.exe -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source}
Write-Host 'Group 3 | 192.168.1.109 | Open gripper, wrist only. Keep hands away.'
Write-Host 'Watch from the side. Hold 7 only while clear. Release or SPACE to stop.'
Write-Host 'Stop before contact. Q saves measured steps. Ctrl+C cancels.'
if((Read-Host 'Type GO to enable manual teaching') -cne 'GO'){return}
& $python (Join-Path $PSScriptRoot 'arm_wide_keys.py') 192.168.1.109 --wrist
if($LASTEXITCODE -ne 0){Write-Host 'Session stopped. Check the last message above.'}
