@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "pwsh=%UAV_WINDOWS_PWSH%"
if defined pwsh if exist "%pwsh%" goto run
set "pwsh=%~dp0..\..\..\.windows\powershell\pwsh.exe"
if exist "%pwsh%" goto run
set "pwsh=%ProgramFiles%\PowerShell\7\pwsh.exe"
if exist "%pwsh%" goto run
where.exe /q pwsh.exe
if not errorlevel 1 (
    set "pwsh=pwsh.exe"
    goto run
)
call "%~dp0..\..\..\Setup-Windows.cmd" -Mode Tools
if errorlevel 1 exit /b 1
set "pwsh=%~dp0..\..\..\.windows\powershell\pwsh.exe"

:run
"%pwsh%" -NoLogo -NoProfile -File "%~dp0Run-Demonstration.ps1" %*
set "run_exit=%errorlevel%"

:finish
if defined WIA3002_NO_PAUSE exit /b %run_exit%
for %%a in (%*) do if /i "%%~a"=="-NonInteractive" exit /b %run_exit%
echo Press any key to close this launcher. The demonstration windows will stay open.
pause >nul
exit /b %run_exit%
