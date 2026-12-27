@echo off
setlocal EnableExtensions DisableDelayedExpansion
call "%~dp0Run-Qingyun.cmd" -Mode Demo %*
exit /b %errorlevel%
