#!/usr/bin/env python3
"""Publish a test 360-degree laser scan and check SLAM response."""

import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid


class LidarTester(Node):
    def __init__(self):
        super().__init__('lidar_tester')
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.map_received = False

    def map_cb(self, msg: OccupancyGrid):
        self.map_received = True
        print(f"✅ /map received: {msg.info.width}x{msg.info.height} cells @ {msg.info.resolution}m resolution!")

    def send_scan(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_link'
        msg.angle_min = -3.14159
        msg.angle_max = 3.14159
        msg.angle_increment = 6.28318 / 360.0
        msg.range_min = 0.15
        msg.range_max = 12.0
        msg.ranges = [3.0] * 360  # 3m perimeter circle
        self.scan_pub.publish(msg)
        print("📡 Sent 360-degree LiDAR scan with 360 beams on /scan!")


def main():
    rclpy.init()
    tester = LidarTester()
    for _ in range(5):
        tester.send_scan()
        rclpy.spin_once(tester, timeout_sec=0.5)
        time.sleep(0.2)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
