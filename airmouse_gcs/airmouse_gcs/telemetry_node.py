#!/usr/bin/env python3
"""Telemetry Node for NIDAR AirMouse.

Summarizes battery voltage, altitude, velocity, and drone pose status into a unified
JSON packet for the Ground Control Station HUD and real-time flight instruments.
"""

import json
from typing import Dict, Any
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range


class TelemetryNode(Node):
    def __init__(self):
        super().__init__('telemetry_node')

        self.telemetry: Dict[str, Any] = {
            'x': 0.0,
            'y': 0.0,
            'z': 0.0,
            'vx': 0.0,
            'vy': 0.0,
            'vz': 0.0,
            'ground_clearance_m': 1.2,
            'battery_v': 12.2,
            'battery_pct': 88.0,
            'flight_mode': 'OFFBOARD',
            'armed': True
        }

        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/vehicle_odometry', self.odom_callback, 10
        )
        self.alt_sub = self.create_subscription(
            Range, '/rangefinder/altitude', self.alt_callback, 10
        )
        self.px4_sub = self.create_subscription(
            String, '/airmouse/px4/state', self.px4_callback, 10
        )

        # Publisher for GCS
        self.telem_pub = self.create_publisher(String, '/gcs/telemetry', 10)
        self.timer = self.create_timer(0.2, self.publish_telemetry)  # 5 Hz

        self.get_logger().info('Telemetry Node active (streaming 5 Hz flight metrics).')

    def odom_callback(self, msg: Odometry):
        self.telemetry['x'] = round(msg.pose.pose.position.x, 2)
        self.telemetry['y'] = round(msg.pose.pose.position.y, 2)
        self.telemetry['z'] = round(msg.pose.pose.position.z, 2)
        self.telemetry['vx'] = round(msg.twist.twist.linear.x, 2)
        self.telemetry['vy'] = round(msg.twist.twist.linear.y, 2)
        self.telemetry['vz'] = round(msg.twist.twist.linear.z, 2)

    def alt_callback(self, msg: Range):
        self.telemetry['ground_clearance_m'] = round(msg.range, 2)

    def px4_callback(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.telemetry['battery_v'] = d.get('battery_voltage', 12.2)
            self.telemetry['battery_pct'] = d.get('battery_percentage', 88.0)
            self.telemetry['flight_mode'] = d.get('flight_mode', 'OFFBOARD')
            self.telemetry['armed'] = d.get('armed', False)
        except Exception:
            pass

    def publish_telemetry(self):
        out = String()
        out.data = json.dumps(self.telemetry)
        self.telem_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
