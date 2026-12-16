@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "flight_pwsh=%UAV_WINDOWS_PWSH%"
if defined flight_pwsh goto run
set "flight_pwsh=%~dp0.windows\powershell\pwsh.exe"
if exist "%flight_pwsh%" goto run
set "flight_pwsh=%ProgramFiles%\PowerShell\7\pwsh.exe"
if exist "%flight_pwsh%" goto run
set "flight_pwsh=pwsh.exe"
where.exe /q pwsh.exe
if not errorlevel 1 (
    set "flight_pwsh=pwsh.exe"
    goto run
)
call "%~dp0Setup-Windows.cmd" -Mode Tools
if errorlevel 1 exit /b 1
set "flight_pwsh=%~dp0.windows\powershell\pwsh.exe"

:run
"%flight_pwsh%" -NoLogo -NoProfile -File "%~dp0setup\flight-guest\Open-Guest.ps1" %*
set "rc=%errorlevel%"

:finish
if "%rc%"=="0" exit /b 0
for %%a in (%*) do if /i "%%~a"=="-NonInteractive" exit /b %rc%
pause
exit /b %rc%
