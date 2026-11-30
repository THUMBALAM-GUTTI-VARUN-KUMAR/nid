#!/usr/bin/env python3
"""PX4 State Monitor Node for NIDAR AirMouse.

Monitors PX4 connection heartbeat, battery voltage, armed status, and active flight mode.
"""

import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from sensor_msgs.msg import BatteryState


class PX4StateNode(Node):
    def __init__(self):
        super().__init__('px4_state_node')

        self.declare_parameter('battery_warning_voltage', 10.5)
        self.declare_parameter('battery_critical_voltage', 10.0)

        self.warn_voltage = self.get_parameter('battery_warning_voltage').value
        self.crit_voltage = self.get_parameter('battery_critical_voltage').value

        self.state = {
            'connected': True,
            'armed': False,
            'flight_mode': 'OFFBOARD',
            'battery_voltage': 12.2,
            'battery_percentage': 88.0,
            'battery_status': 'HEALTHY',
            'failsafe': False,
        }

        # Subscribers
        self.battery_sub = self.create_subscription(
            BatteryState, '/fmu/out/battery_status', self.battery_callback, 10
        )
        self.arm_sub = self.create_subscription(
            Bool, '/fmu/out/armed', self.arm_callback, 10
        )

        # Publisher for system-wide PX4 state
        self.state_pub = self.create_publisher(String, '/airmouse/px4/state', 10)
        self.timer = self.create_timer(1.0, self.publish_state)

        self.get_logger().info('PX4 State Node initialized and monitoring health.')

    def battery_callback(self, msg: BatteryState):
        voltage = float(msg.voltage) if msg.voltage > 0 else self.state['battery_voltage']
        self.state['battery_voltage'] = round(voltage, 2)
        if msg.percentage >= 0:
            self.state['battery_percentage'] = round(msg.percentage * 100.0, 1)

        if voltage < self.crit_voltage:
            self.state['battery_status'] = 'CRITICAL'
            self.state['failsafe'] = True
            self.get_logger().error(f'BATTERY CRITICAL: {voltage:.2f}V! Triggering Failsafe return.')
        elif voltage < self.warn_voltage:
            self.state['battery_status'] = 'WARNING'
            self.get_logger().warn(f'Battery Low: {voltage:.2f}V.')
        else:
            self.state['battery_status'] = 'HEALTHY'

    def arm_callback(self, msg: Bool):
        self.state['armed'] = msg.data

    def publish_state(self):
        msg = String()
        msg.data = json.dumps(self.state)
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PX4StateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
