@echo off
title NIDAR AirMouse - Separate Native Desktop Windows
color 0b
echo =================================================================
echo       NIDAR AirMouse - Separate Native Windows Runner
echo =================================================================
echo Opening 4 independent desktop windows:
echo   1. Camera ^& Optical Flow
echo   2. Top-Down Trajectory Map
echo   3. 2D Occupancy Grid
echo   4. Telemetry HUD
echo.
echo Controls: [SPACE] Pause/Resume  [r] Reset Path  [q] Quit
echo =================================================================
python "%~dp0run_separate_windows.py" --video "%~dp0..\data\indoor_test.mp4" --loop
pause
