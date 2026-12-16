@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Log %*
exit /b %errorlevel%
