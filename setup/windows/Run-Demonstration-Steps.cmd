@echo off
call "%~dp0demo\Launch.cmd" -Workflow Steps %*
exit /b %errorlevel%
