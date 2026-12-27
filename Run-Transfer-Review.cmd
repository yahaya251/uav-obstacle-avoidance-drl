@echo off
setlocal
call "%~dp0Run-Qingyun.cmd" -Mode Transfer %*
set "status=%errorlevel%"
if not "%status%"=="0" if "%~1"=="" pause
exit /b %status%
