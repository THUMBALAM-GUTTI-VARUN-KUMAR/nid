@echo off
title NIDAR AirMouse - ROS 2 Live Pose Stream
color 0a
wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; python3 /mnt/c/nidar/scripts/pose_stream.py"
pause
