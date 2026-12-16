@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Test %*
exit /b %errorlevel%
