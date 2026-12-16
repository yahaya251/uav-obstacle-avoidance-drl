@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Orbit %*
exit /b %errorlevel%
