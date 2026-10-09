#!/usr/bin/env python3
"""
NIDAR AirMouse - Clean In-Place Console Pose Monitor
Displays live drone 3D position and orientation without scrolling.
"""

import sys
import math
import time

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
    from diagnostic_msgs.msg import DiagnosticStatus
except ImportError:
    print("Error: ROS 2 environment not sourced.")
    sys.exit(1)


class PoseMonitor(Node):
    def __init__(self):
        super().__init__('pose_monitor')
        self.sub_pose = self.create_subscription(
            PoseStamped, '/visual_slam/pose', self.pose_cb, 10
        )
        self.msg_count = 0
        self.start_time = time.time()
        self.prev_time = time.time()
        self.prev_pos = None
        self.total_dist = 0.0

        # Print header once
        print("\033[2J\033[H", end="")  # Clear screen
        print("==================================================================")
        print("         NIDAR AirMouse - Visual SLAM Ground Station Monitor      ")
        print("==================================================================")
        print(" Coordinate Frame: ROS 2 FLU (X: Forward, Y: Left, Z: Up) in METERS")
        print(" Press Ctrl+C to exit.")
        print("------------------------------------------------------------------")

    def pose_cb(self, msg: PoseStamped):
        self.msg_count += 1
        now = time.time()

        px = msg.pose.position.x
        py = msg.pose.position.y
        pz = msg.pose.position.z

        # Quaternion to approximate yaw in degrees
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))

        # Speed estimation
        speed = 0.0
        dt = now - self.prev_time
        if self.prev_pos is not None and dt > 0.01:
            dx = px - self.prev_pos[0]
            dy = py - self.prev_pos[1]
            dz = pz - self.prev_pos[2]
            dist_step = math.sqrt(dx*dx + dy*dy + dz*dz)
            self.total_dist += dist_step
            speed = dist_step / dt

        self.prev_pos = (px, py, pz)
        self.prev_time = now

        fps = self.msg_count / max(0.1, (now - self.start_time))

        # Move cursor to line 6 and overwrite
        sys.stdout.write(f"\033[6;1H")
        sys.stdout.write(f" Frames Processed : {self.msg_count:<8} (Streaming @ {fps:4.1f} Hz)\n")
        sys.stdout.write(f" Position (Meters): X = {px:+7.2f} m  (Forward/Back)\n")
        sys.stdout.write(f"                    Y = {py:+7.2f} m  (Left/Right)\n")
        sys.stdout.write(f"                    Z = {pz:+7.2f} m  (Altitude Up/Down)\n")
        sys.stdout.write(f" Drone Heading    : Yaw = {yaw_deg:+6.1f} deg\n")
        sys.stdout.write(f" Est. Speed       : {speed:5.2f} m/s | Total Dist: {self.total_dist:6.2f} m\n")
        sys.stdout.write("------------------------------------------------------------------\n")
        sys.stdout.flush()


def main():
    rclpy.init()
    node = PoseMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        print("\nGround Station Monitor stopped cleanly.")


if __name__ == '__main__':
    main()
