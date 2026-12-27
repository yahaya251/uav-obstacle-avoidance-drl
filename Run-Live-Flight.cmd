@echo off
setlocal EnableExtensions DisableDelayedExpansion
rem Named legacy studies and original numeric stage arguments select the previous workflow.
for %%a in (%*) do (
    for %%b in (-Study -UseExistingResults -Stage -Step -Train -Show -Resume -Approach -MainOnly) do if /I "%%~a"=="%%b" goto historical
)
call "%~dp0Run-Qingyun.cmd" -Mode Live %*
set "rc=%errorlevel%"
if not "%rc%"=="0" if "%~1"=="" pause
exit /b %rc%

:historical
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Live %*
exit /b %errorlevel%
