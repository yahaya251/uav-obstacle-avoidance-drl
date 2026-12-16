@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Check %*
exit /b %errorlevel%
