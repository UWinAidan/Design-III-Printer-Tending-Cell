@echo off
setlocal
title Design III - ROS 2 Foxglove Demo
for %%I in ("%~dp0..\ros2_ws") do set "ROS_WORKSPACE=%%~fI"
wsl.exe --distribution Ubuntu-24.04 --cd "%ROS_WORKSPACE%" -- bash scripts/run_foxglove_demo.sh %*
pause
