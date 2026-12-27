@echo off
setlocal EnableExtensions DisableDelayedExpansion
call "%~dp0Run-Qingyun.cmd" -Mode Full %*
exit /b %errorlevel%
