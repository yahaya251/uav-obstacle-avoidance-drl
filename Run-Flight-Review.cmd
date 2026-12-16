@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow View %*
exit /b %errorlevel%
