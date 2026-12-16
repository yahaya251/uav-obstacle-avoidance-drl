@echo off
call "%~dp0setup\windows\Run-Windows.cmd" %*
exit /b %errorlevel%
