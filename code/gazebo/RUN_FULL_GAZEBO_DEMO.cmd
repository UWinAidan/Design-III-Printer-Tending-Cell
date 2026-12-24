@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0RUN_FULL_GAZEBO_DEMO.ps1" %*
pause
