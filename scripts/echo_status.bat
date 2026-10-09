@echo off
title ROS 2 Jazzy - Live /visual_slam/status Stream
color 0b
echo ============================================================
echo   NIDAR AirMouse - Live ROS 2 /visual_slam/status Stream
echo ============================================================
echo.
wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; ros2 topic echo /visual_slam/status"
pause
