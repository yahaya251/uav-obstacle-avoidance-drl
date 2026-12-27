@echo off
setlocal EnableExtensions DisableDelayedExpansion
rem Keep explicitly named studies and numbered legacy stages reproducible.
for %%a in (%*) do (
    for %%b in (-Study -UseExistingResults -Stage -Step -Train -Show -Resume -Approach -MainOnly -Case) do if /I "%%~a"=="%%b" goto historical
)
for /L %%i in (1,1,19) do (
    if "%~1"=="%%i" goto historical
    if "%~1"=="0%%i" goto historical
)
call "%~dp0Run-Qingyun-Steps.cmd" %*
exit /b %errorlevel%

:historical
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Steps %*
exit /b %errorlevel%
