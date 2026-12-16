@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Transfer %*
exit /b %errorlevel%
