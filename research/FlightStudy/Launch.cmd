@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "runner=%UAV_WINDOWS_PWSH%"
if defined runner if exist "%runner%" goto run
set "runner=%~dp0..\..\.windows\powershell\pwsh.exe"
if exist "%runner%" goto run
set "runner=%ProgramFiles%\PowerShell\7\pwsh.exe"
if exist "%runner%" goto run
where.exe /q pwsh.exe
if not errorlevel 1 (
    set "runner=pwsh.exe"
    goto run
)
for %%a in (%*) do if /I "%%~a"=="-Offline" (
    echo Offline viewing requires PowerShell 7. Run Setup-Windows.cmd -Mode Replay while online.
    exit /b 1
)
call "%~dp0..\..\Setup-Windows.cmd" -Mode Tools
if errorlevel 1 exit /b 1
set "runner=%~dp0..\..\.windows\powershell\pwsh.exe"

:run
"%runner%" -NoLogo -NoProfile -File "%~dp0Run.ps1" %*
set "status=%errorlevel%"
for %%a in (%*) do if /I "%%~a"=="-NonInteractive" goto done
if not "%~3"=="" goto done
if not "%status%"=="0" pause
if "%status%"=="0" if /I "%~2"=="Check" pause
:done
exit /b %status%
