#!/usr/bin/env python3
"""
NIDAR AirMouse - Clean Throttled Pose Streamer
Streams live pose updates at a comfortable, readable ~3 Hz rate.
Works seamlessly in any terminal without screen flooding or ANSI issues.
"""

import sys
import time
import math

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped
except ImportError:
    print("Error: ROS 2 environment not sourced.")
    sys.exit(1)


class PoseStreamer(Node):
    def __init__(self):
        super().__init__('pose_streamer')
        self.sub_pose = self.create_subscription(
            PoseStamped, '/visual_slam/pose', self.pose_cb, 10
        )
        self.msg_count = 0
        self.last_print_time = 0.0
        self.prev_pos = None
        self.total_dist = 0.0

        print("=======================================================================================")
        print("                NIDAR AirMouse - Live Visual SLAM Telemetry Stream                    ")
        print("=======================================================================================")
        print(" Metric FLU Frame: X = Forward (m) | Y = Left (m) | Z = Altitude Up (m)")
        print(" Press Ctrl+C at any time to stop.")
        print("---------------------------------------------------------------------------------------")
        print(f" {'Timestamp':<8} | {'Seq':<6} | {'X (m)':<7} | {'Y (m)':<7} | {'Z (m)':<7} | {'Yaw (deg)':<9} | {'Speed':<8} | {'Status'}")
        print("---------------------------------------------------------------------------------------")

    def pose_cb(self, msg: PoseStamped):
        self.msg_count += 1
        now = time.time()

        # Throttle display to ~3 times per second (every 0.30s) so it's readable
        if (now - self.last_print_time) < 0.30:
            return

        px = msg.pose.position.x
        py = msg.pose.position.y
        pz = msg.pose.position.z

        # Orientation yaw in degrees
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.degrees(math.atan2(siny, cosy))

        # Velocity
        speed = 0.0
        dt = now - self.last_print_time
        if self.prev_pos is not None and dt > 0.05:
            dx = px - self.prev_pos[0]
            dy = py - self.prev_pos[1]
            dz = pz - self.prev_pos[2]
            d = math.sqrt(dx*dx + dy*dy + dz*dz)
            self.total_dist += d
            speed = d / dt

        self.prev_pos = (px, py, pz)
        self.last_print_time = now

        time_str = time.strftime("%H:%M:%S")
        print(f" {time_str} | #{self.msg_count:<5} | {px:+7.2f} | {py:+7.2f} | {pz:+7.2f} | {yaw:+8.1f}  | {speed:5.2f}m/s | TRACKING_OK")
        sys.stdout.flush()


def main():
    rclpy.init()
    node = PoseStreamer()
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
        print("\nTelemetry stream ended cleanly.")


if __name__ == '__main__':
    main()
