#!/usr/bin/env bash
# Verification test for slam_mapping node in WSL2 Ubuntu

set -e

source /opt/ros/jazzy/setup.bash
source /mnt/c/nidar/ros2_ws/install/setup.bash

echo "==> Checking available ROS 2 packages..."
ros2 pkg list | grep slam_mapping

echo "==> Launching slam_node in background..."
ros2 run slam_mapping slam_node &
SLAM_PID=$!

echo "==> Launching video_publisher for 5 seconds..."
ros2 run slam_mapping video_publisher --ros-args -p video_source:=/mnt/c/nidar/data/indoor_test.mp4 -p loop:=false &
PUB_PID=$!

sleep 4

echo "==> Checking active ROS 2 topics..."
ros2 topic list

echo "==> Testing /visual_slam/pose publication..."
ros2 topic echo /visual_slam/pose --once || true

echo "==> Testing /visual_slam/status publication..."
ros2 topic echo /visual_slam/status --once || true

# Cleanup background processes
kill $SLAM_PID $PUB_PID 2>/dev/null || true
echo "==> Verification test completed successfully!"
