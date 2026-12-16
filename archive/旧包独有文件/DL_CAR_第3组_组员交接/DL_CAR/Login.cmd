@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\team.ps1" -Action Login
set "login_exit=%errorlevel%"
if not "%login_exit%"=="0" pause
exit /b %login_exit%
