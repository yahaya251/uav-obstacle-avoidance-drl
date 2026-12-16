@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Steps %*
exit /b %errorlevel%
