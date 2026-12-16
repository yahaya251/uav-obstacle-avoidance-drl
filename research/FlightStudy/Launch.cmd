@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "runner=%UAV_WINDOWS_PWSH%"
if defined runner if exist "%runner%" goto run
set "runner=%~dp0..\..\.windows\powershell\pwsh.exe"
if exist "%runner%" goto run
set "runner=%ProgramFiles%\PowerShell\7\pwsh.exe"
if exist "%runner%" goto run
where.exe /q pwsh.exe
if errorlevel 1 (
    echo Install PowerShell 7 or set UAV_WINDOWS_PWSH.
    exit /b 1
)
set "runner=pwsh.exe"
:run
"%runner%" -NoLogo -NoProfile -File "%~dp0Run.ps1" %*
set "status=%errorlevel%"
if not "%~3"=="" goto done
if not "%status%"=="0" pause
if "%status%"=="0" if /I "%~2"=="Check" pause
:done
exit /b %status%
