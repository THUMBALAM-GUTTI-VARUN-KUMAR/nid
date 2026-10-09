#!/usr/bin/env bash
# Fix numpy and rebuild workspace

set -e

echo "==> Cleaning local pip numpy to prevent C-API ABI mismatch..."
pip3 uninstall -y numpy 2>/dev/null || true

source /opt/ros/jazzy/setup.bash

cd /mnt/c/nidar/ros2_ws
colcon build --symlink-install

echo "==> Package rebuilt successfully!"
