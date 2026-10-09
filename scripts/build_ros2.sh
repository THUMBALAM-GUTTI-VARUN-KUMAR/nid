#!/usr/bin/env bash
# Build slam_mapping ROS 2 workspace in WSL2 Ubuntu

set -e

source /opt/ros/jazzy/setup.bash

echo "==> Ensuring Python dependencies in Ubuntu..."
pip3 install pyyaml numpy opencv-python --break-system-packages 2>/dev/null || true

WS_DIR="/mnt/c/nidar/ros2_ws"
cd "$WS_DIR"

echo "==> Building slam_mapping with colcon..."
colcon build --symlink-install

echo "==> Build successful!"
source "$WS_DIR/install/setup.bash"
ros2 pkg list | grep slam_mapping
