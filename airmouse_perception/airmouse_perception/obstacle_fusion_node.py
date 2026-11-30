#!/usr/bin/env python3
"""Obstacle Fusion Node for NIDAR AirMouse.

Combines 360-degree LiDAR sector clearances (front, left, right, rear) with
downward ground clearance from the TF-Luna into one unified safety status.
"""

import json
from typing import Dict, Any

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from sensor_msgs.msg import Range


class ObstacleFusionNode(Node):
    def __init__(self):
        super().__init__('obstacle_fusion_node')

        self.declare_parameter('min_flight_altitude_m', 0.5)
        self.declare_parameter('max_flight_altitude_m', 2.2)

        self.min_alt = self.get_parameter('min_flight_altitude_m').value
        self.max_alt = self.get_parameter('max_flight_altitude_m').value

        self.last_lidar: Dict[str, Any] = {
            'front_clearance_m': 5.0,
            'left_clearance_m': 5.0,
            'right_clearance_m': 5.0,
            'rear_clearance_m': 5.0,
            'closest_dist_m': 5.0,
            'recommended_action': 'PROCEED',
            'front_stop_flag': False,
            'front_slow_flag': False,
        }
        self.ground_altitude_m = 1.2

        # Subscribers
        self.sector_sub = self.create_subscription(
            String, '/perception/obstacle_sectors', self.sector_callback, 10
        )
        self.alt_sub = self.create_subscription(
            Range, '/rangefinder/altitude', self.range_callback, 10
        )

        # Publisher for fused safety status
        self.safety_pub = self.create_publisher(String, '/perception/safety_summary', 10)
        self.timer = self.create_timer(0.1, self.publish_safety)  # 10 Hz

        self.get_logger().info('Obstacle Fusion Node active (fusing 360 LiDAR + TF-Luna altitude).')

    def sector_callback(self, msg: String):
        try:
            self.last_lidar = json.loads(msg.data)
        except Exception:
            pass

    def range_callback(self, msg: Range):
        self.ground_altitude_m = float(msg.range)

    def publish_safety(self):
        alt_ok = (self.min_alt <= self.ground_altitude_m <= self.max_alt)
        alt_alert = 'NORMAL'
        if self.ground_altitude_m < self.min_alt:
            alt_alert = 'TOO_LOW'
        elif self.ground_altitude_m > self.max_alt:
            alt_alert = 'TOO_HIGH'

        fused = {
            'altitude_m': round(self.ground_altitude_m, 2),
            'altitude_status': alt_alert,
            'altitude_ok': alt_ok,
            'lidar_front_m': self.last_lidar.get('front_clearance_m', 5.0),
            'lidar_left_m': self.last_lidar.get('left_clearance_m', 5.0),
            'lidar_right_m': self.last_lidar.get('right_clearance_m', 5.0),
            'lidar_rear_m': self.last_lidar.get('rear_clearance_m', 5.0),
            'closest_obstacle_m': self.last_lidar.get('closest_dist_m', 5.0),
            'front_blocked': self.last_lidar.get('front_stop_flag', False),
            'front_slow': self.last_lidar.get('front_slow_flag', False),
            'action': self.last_lidar.get('recommended_action', 'PROCEED'),
            'safe_to_navigate': bool(alt_ok and not self.last_lidar.get('front_stop_flag', False))
        }

        out = String()
        out.data = json.dumps(fused)
        self.safety_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
