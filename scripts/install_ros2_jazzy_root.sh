#!/usr/bin/env bash
# Automated root installer for ROS 2 Jazzy on Ubuntu 24.04 (Noble)

set -e
export DEBIAN_FRONTEND=noninteractive

echo "==> Configuring Ubuntu universe repository..."
apt-get update
apt-get install -y software-properties-common curl gnupg lsb-release
add-apt-repository -y universe

echo "==> Adding ROS 2 GPG key..."
install -m 0755 -d /etc/apt/keyrings
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /etc/apt/keyrings/ros-archive-keyring.gpg

echo "==> Adding ROS 2 Jazzy repository..."
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null

echo "==> Updating package indices..."
apt-get update

echo "==> Installing ROS 2 Jazzy base & colcon build tools..."
apt-get install -y \
    ros-jazzy-ros-base \
    ros-jazzy-cv-bridge \
    ros-jazzy-tf2-ros \
    ros-jazzy-nav-msgs \
    ros-jazzy-sensor-msgs \
    ros-jazzy-geometry-msgs \
    ros-jazzy-diagnostic-msgs \
    python3-colcon-common-extensions \
    python3-pip \
    python3-pytest

echo "==> ROS 2 Jazzy packages installed successfully!"
