@echo off
setlocal EnableExtensions DisableDelayedExpansion
call "%~dp0Run-Qingyun.cmd" -Mode Desktop %*
exit /b %errorlevel%
