@echo off
title NIDAR AirMouse - RViz2 3D Visualizer (WSLg)
color 0b
echo ==================================================================
echo       NIDAR AirMouse - RViz2 3D SLAM and Survivor Visualizer
echo ==================================================================
echo Launching RViz2 via WSLg hardware acceleration...
echo Viewing:
echo   - 3D Drone Pose and Orientation Axis
echo   - 3D Real-time Flight Trajectory Path
echo   - 2D Occupancy Grid Map
echo   - Camera Feed Overlay
echo   - Red 3D Survivor Markers and Target IDs (Raksha's Module)
echo ==================================================================
echo.
wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; source /mnt/c/nidar/ros2_ws/install/setup.bash; rviz2 -d /mnt/c/nidar/ros2_ws/src/slam_mapping/rviz/slam_view.rviz"
pause
