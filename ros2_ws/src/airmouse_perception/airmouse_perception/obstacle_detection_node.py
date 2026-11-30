#!/usr/bin/env python3
"""360-Degree LiDAR Obstacle Detection Node for NIDAR AirMouse.

Scans full 360-degree LiDAR ranges (LD19 / Gazebo /scan) to flag walls, partitions,
and obstacles entering the drone's safety radius across all 4 directional sectors.
"""

import math
import json
from typing import Dict, Any
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class ObstacleDetectionNode(Node):
    def __init__(self):
        super().__init__('obstacle_detection_node')

        self.declare_parameter('lidar_scan_topic', '/scan')
        self.declare_parameter('stop_distance_m', 0.65)
        self.declare_parameter('slowdown_distance_m', 1.20)
        self.declare_parameter('critical_distance_m', 0.40)
        self.declare_parameter('front_cone_half_angle_deg', 45.0)

        scan_topic = self.get_parameter('lidar_scan_topic').value
        self.stop_dist = self.get_parameter('stop_distance_m').value
        self.slow_dist = self.get_parameter('slowdown_distance_m').value
        self.crit_dist = self.get_parameter('critical_distance_m').value
        self.front_half_angle = math.radians(self.get_parameter('front_cone_half_angle_deg').value)

        # Subscriber: 360-degree LaserScan
        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, 10
        )

        # Publisher: Processed 360 sector clearances
        self.sector_pub = self.create_publisher(String, '/perception/obstacle_sectors', 10)

        self.get_logger().info(
            f'360 LiDAR Obstacle Detection Node active on "{scan_topic}". '
            f'Stop radius: {self.stop_dist}m, Slowdown radius: {self.slow_dist}m.'
        )

    def scan_callback(self, msg: LaserScan):
        if not msg.ranges:
            return

        ranges = np.array(msg.ranges, dtype=np.float32)
        angles = np.array([
            msg.angle_min + i * msg.angle_increment for i in range(len(ranges))
        ], dtype=np.float32)

        # Normalize angles to [-pi, +pi]
        angles = (angles + np.pi) % (2.0 * np.pi) - np.pi

        # Filter valid range values
        valid_mask = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        if not np.any(valid_mask):
            return

        valid_ranges = ranges[valid_mask]
        valid_angles = angles[valid_mask]

        # 360 Sector Definitions
        # Front: [-45 deg, +45 deg]
        front_mask = np.abs(valid_angles) <= self.front_half_angle
        # Left: [+45 deg, +135 deg]
        left_mask = (valid_angles > self.front_half_angle) & (valid_angles <= math.radians(135.0))
        # Right: [-135 deg, -45 deg]
        right_mask = (valid_angles >= math.radians(-135.0)) & (valid_angles < -self.front_half_angle)
        # Rear: remaining angles beyond +-135 deg
        rear_mask = np.abs(valid_angles) > math.radians(135.0)

        def min_clearance(mask: np.ndarray, default: float = 12.0) -> float:
            sub = valid_ranges[mask]
            return float(np.min(sub)) if len(sub) > 0 else default

        dist_front = min_clearance(front_mask)
        dist_left = min_clearance(left_mask)
        dist_right = min_clearance(right_mask)
        dist_rear = min_clearance(rear_mask)

        # Global closest 360 obstacle
        min_idx = np.argmin(valid_ranges)
        closest_dist = float(valid_ranges[min_idx])
        closest_angle_deg = float(math.degrees(valid_angles[min_idx]))

        summary: Dict[str, Any] = {
            'timestamp': float(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9),
            'lidar_type': '360_2D_LD19',
            'front_clearance_m': round(dist_front, 3),
            'left_clearance_m': round(dist_left, 3),
            'right_clearance_m': round(dist_right, 3),
            'rear_clearance_m': round(dist_rear, 3),
            'closest_dist_m': round(closest_dist, 3),
            'closest_angle_deg': round(closest_angle_deg, 1),
            'front_stop_flag': bool(dist_front <= self.stop_dist),
            'front_slow_flag': bool(dist_front <= self.slow_dist),
            'critical_emergency_flag': bool(closest_dist <= self.crit_dist),
            'recommended_action': 'PROCEED'
        }

        if summary['critical_emergency_flag']:
            summary['recommended_action'] = 'EMERGENCY_STOP'
        elif summary['front_stop_flag']:
            # Pick side with larger clearance
            summary['recommended_action'] = 'TURN_LEFT' if dist_left > dist_right else 'TURN_RIGHT'
        elif summary['front_slow_flag']:
            summary['recommended_action'] = 'SLOW_DOWN'

        out = String()
        out.data = json.dumps(summary)
        self.sector_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
