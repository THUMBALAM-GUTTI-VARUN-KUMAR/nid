@echo off
title NIDAR AirMouse - Survivor Detection Trigger (Raksha Module Test)
color 0c
echo ==================================================================
echo      NIDAR AirMouse - Send Simulated Survivor Detection (Phase 6)
echo ==================================================================
echo Publishing simulated human survivor detection to /survivor_detections...
echo Watch RViz2 or the SLAM node log for 3D localization pin!
echo ==================================================================
echo.
wsl -d Ubuntu -e bash -c "source /opt/ros/jazzy/setup.bash; python3 /mnt/c/nidar/scripts/mock_survivor_detector.py"
pause
