#!/usr/bin/env bash
# Setup and Build Script for NIDAR AirMouse ROS 2 Package in WSL2 Ubuntu 24.04 (Noble)

set -e

echo "=================================================================="
echo "    NIDAR AirMouse — ROS 2 Jazzy Setup & Workspace Builder"
echo "=================================================================="

# Check Ubuntu version
UBUNTU_CODENAME=$(lsb_release -cs 2>/dev/null || echo "noble")
echo "Detected Ubuntu release: $UBUNTU_CODENAME"

# 1. Install ROS 2 Jazzy if not present
if ! command -v ros2 &> /dev/null; then
    echo "ROS 2 not found. Adding ROS 2 Jazzy apt repository..."
    sudo apt update && sudo apt install -y curl gnupg lsb-release
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $UBUNTU_CODENAME main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt update
    sudo apt install -y ros-jazzy-ros-base ros-jazzy-cv-bridge ros-jazzy-tf2-ros ros-jazzy-nav-msgs python3-colcon-common-extensions python3-pip
fi

# 2. Source ROS 2 base environment
source /opt/ros/jazzy/setup.bash

# 3. Build workspace
WS_DIR="/mnt/c/nidar/ros2_ws"
echo "Building workspace at $WS_DIR..."
cd "$WS_DIR"

# Install Python requirements
pip3 install pyyaml numpy opencv-python --break-system-packages 2>/dev/null || true

# Colcon build
colcon build --symlink-install

echo "=================================================================="
echo "Build complete! To run the ROS 2 node, execute in WSL2:"
echo ""
echo "  source /opt/ros/jazzy/setup.bash"
echo "  source /mnt/c/nidar/ros2_ws/install/setup.bash"
echo "  ros2 launch slam_mapping slam_mapping.launch.py"
echo "=================================================================="
