@echo off
setlocal
title Design III - UR5 Printer Cell
echo Opening the UR5 printer-cell concept scene in Ubuntu / Gazebo...
echo Close older Gazebo simulations before running this launcher.
for %%I in ("%~dp0..\ros2_ws") do set "ROS_WORKSPACE=%%~fI"
wsl.exe --distribution Ubuntu-24.04 --cd "%ROS_WORKSPACE%" -- bash scripts/show_gazebo_scene.sh
echo.
echo If Gazebo did not open, copy the error above and send it to Ben's chat.
pause
