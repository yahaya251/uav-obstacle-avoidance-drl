@echo off
setlocal EnableExtensions DisableDelayedExpansion
rem Keep explicitly named studies and numbered legacy stages reproducible.
for %%a in (%*) do (
    for %%b in (-Study -UseExistingResults -Stage -Step -Train -Show -Resume -Approach -MainOnly -Case) do if /I "%%~a"=="%%b" goto historical
)
call "%~dp0Run-Qingyun-Full.cmd" %*
exit /b %errorlevel%

:historical
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Full %*
exit /b %errorlevel%
