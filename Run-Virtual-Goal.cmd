@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow VirtualGoal %*
exit /b %errorlevel%
