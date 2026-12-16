@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Full %*
exit /b %errorlevel%
