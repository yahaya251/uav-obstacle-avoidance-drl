@echo off
call "%~dp0demo\Launch.cmd" -Workflow All %*
exit /b %errorlevel%
