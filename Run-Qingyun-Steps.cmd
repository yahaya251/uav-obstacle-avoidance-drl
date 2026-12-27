@echo off
setlocal EnableExtensions DisableDelayedExpansion
call "%~dp0Run-Qingyun.cmd" -Mode Steps %*
exit /b %errorlevel%
