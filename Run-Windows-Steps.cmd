@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow WindowsSteps %*
exit /b %errorlevel%
