@echo off
call "%~dp0research\FlightStudy\Launch.cmd" -Workflow Gazebo %*
exit /b %errorlevel%
