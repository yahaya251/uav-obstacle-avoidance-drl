@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Install %*
exit /b %errorlevel%
