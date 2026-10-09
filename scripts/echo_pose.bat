@echo off
title ROS 2 Jazzy - Live /visual_slam/pose Stream
color 0a
echo ============================================================
echo   NIDAR AirMouse - Live ROS 2 /visual_slam/pose Topic Stream
echo ============================================================
echo Coordinate Conventions (ROS 2 FLU Frame in METERS):
echo   position.x : Forward (+) / Backward (-) in meters
echo   position.y : Left (+)    / Right (-) in meters
echo   position.z : Altitude Up (+) / Down (-) in meters
echo   orientation: Drone attitude quaternion [x, y, z, w]
echo.
echo Press Ctrl+C at any time to pause or exit stream.
echo ============================================================
echo.
wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; ros2 topic echo /visual_slam/pose"
pause
