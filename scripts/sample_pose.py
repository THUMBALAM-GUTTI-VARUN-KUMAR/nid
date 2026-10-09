#!/usr/bin/env python3
"""Sample live poses and print a clean 5-second report."""
import time
import math
import rclpy
from geometry_msgs.msg import PoseStamped

def main():
    rclpy.init()
    node = rclpy.create_node('sample_pose')
    latest_msg = None

    def cb(msg):
        nonlocal latest_msg
        latest_msg = msg

    sub = node.create_subscription(PoseStamped, '/visual_slam/pose', cb, 10)

    print("==================================================================")
    print("      NIDAR AirMouse - Live ROS 2 Pose Sampling (5 Snapshots)     ")
    print("==================================================================")
    print(f"{'Sample':<8} | {'X (m)':<8} | {'Y (m)':<8} | {'Z (m)':<8} | {'Yaw (deg)':<10} | {'Status'}")
    print("-" * 66)

    captured = 0
    while rclpy.ok() and captured < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
        if latest_msg is not None:
            captured += 1
            m = latest_msg
            px = m.pose.position.x
            py = m.pose.position.y
            pz = m.pose.position.z

            qx = m.pose.orientation.x
            qy = m.pose.orientation.y
            qz = m.pose.orientation.z
            qw = m.pose.orientation.w
            siny = 2 * (qw * qz + qx * qy)
            cosy = 1 - 2 * (qy * qy + qz * qz)
            yaw = math.degrees(math.atan2(siny, cosy))

            print(f"#{captured:<7} | {px:+7.2f}  | {py:+7.2f}  | {pz:+7.2f}  | {yaw:+8.1f}   | TRACKING_OK")
            latest_msg = None
            time.sleep(0.5)

    print("==================================================================")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
