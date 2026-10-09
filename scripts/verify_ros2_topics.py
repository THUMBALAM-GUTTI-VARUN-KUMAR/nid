#!/usr/bin/env python3
"""Verification script for ROS 2 slam_mapping topics in WSL2."""

import subprocess
import time
import sys

def run_test():
    print("==> Launching slam_mapping launch file in WSL2...")
    proc = subprocess.Popen(
        ["ros2", "launch", "slam_mapping", "slam_mapping.launch.py",
         "video_source:=/mnt/c/nidar/data/indoor_test.mp4", "launch_video:=true"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True
    )

    time.sleep(6)

    print("==> Checking active topics...")
    topics_out = subprocess.check_output(["ros2", "topic", "list"], text=True)
    print("Active Topics:\n" + topics_out)

    print("==> Echoing /visual_slam/status...")
    try:
        status_out = subprocess.check_output(
            ["timeout", "4", "ros2", "topic", "echo", "/visual_slam/status", "--once"],
            text=True
        )
        print("Status Received:\n" + status_out[:400])
    except Exception as e:
        print(f"Status echo: {e}")

    print("==> Echoing /visual_slam/pose...")
    try:
        pose_out = subprocess.check_output(
            ["timeout", "4", "ros2", "topic", "echo", "/visual_slam/pose", "--once"],
            text=True
        )
        print("Pose Received:\n" + pose_out[:400])
    except Exception as e:
        print(f"Pose echo: {e}")

    proc.terminate()
    try:
        proc.wait(timeout=3)
    except Exception:
        proc.kill()

    print("==> ROS 2 Verification Completed!")

if __name__ == '__main__':
    run_test()
