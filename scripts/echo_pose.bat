@echo off
title NIDAR AirMouse - ROS 2 Live Pose Viewer
color 0a
echo ==================================================================
echo         NIDAR AirMouse - Visual SLAM Pose Ground Station
echo ==================================================================
echo Coordinate Frame: ROS 2 FLU (X: Forward, Y: Left, Z: Up in METERS)
echo.

set opt=%1
if "%opt%"=="" (
    echo   [1] Live Clean HUD   - Fixed display that updates in-place (no scrolling)
    echo   [2] Single Snapshot  - Prints current pose once and exits
    echo   [3] Raw Echo Stream  - Continuous scrolling stream (30 Hz)
    echo.
    choice /C 123 /N /T 3 /D 1 /M "Select mode [1, 2, or 3] (Auto-starting HUD [1] in 3s): "
    set opt=%errorlevel%
)

if "%opt%"=="2" (
    echo.
    echo Fetching current pose snapshot...
    wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; ros2 topic echo --once /visual_slam/pose"
) else if "%opt%"=="3" (
    echo.
    echo Streaming continuous raw ROS 2 pose messages (Press Ctrl+C to stop)...
    wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; ros2 topic echo /visual_slam/pose"
) else (
    echo.
    echo Starting Live Clean HUD (Press Ctrl+C to stop)...
    wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; python3 /mnt/c/nidar/scripts/pose_monitor.py"
)

echo.
pause
