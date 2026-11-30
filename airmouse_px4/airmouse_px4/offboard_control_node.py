#!/usr/bin/env python3
"""Offboard Control Node for NIDAR AirMouse.

Streams continuous velocity setpoints at 20 Hz over MAVLink/micro-XRCE to keep PX4 in Offboard mode.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped


class OffboardControlNode(Node):
    def __init__(self):
        super().__init__('offboard_control_node')

        self.declare_parameter('setpoint_rate_hz', 20.0)
        self.declare_parameter('max_horizontal_speed_mps', 1.2)
        self.declare_parameter('max_vertical_speed_mps', 0.8)

        rate = self.get_parameter('setpoint_rate_hz').value
        self.max_h_speed = self.get_parameter('max_horizontal_speed_mps').value
        self.max_v_speed = self.get_parameter('max_vertical_speed_mps').value

        self.current_cmd = Twist()

        # Subscribe to obstacle-avoidance conditioned velocity
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )

        # Publish 20 Hz offboard setpoint
        self.setpoint_pub = self.create_publisher(
            TwistStamped, '/fmu/in/setpoint_velocity', 10
        )
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.get_logger().info(f'Offboard Control Node streaming setpoints at {rate} Hz.')

    def cmd_vel_callback(self, msg: Twist):
        # Enforce speed caps
        self.current_cmd.linear.x = max(-self.max_h_speed, min(self.max_h_speed, msg.linear.x))
        self.current_cmd.linear.y = max(-self.max_h_speed, min(self.max_h_speed, msg.linear.y))
        self.current_cmd.linear.z = max(-self.max_v_speed, min(self.max_v_speed, msg.linear.z))
        self.current_cmd.angular.z = msg.angular.z

    def timer_callback(self):
        setpoint = TwistStamped()
        setpoint.header.stamp = self.get_clock().now().to_msg()
        setpoint.header.frame_id = 'base_link'
        setpoint.twist = self.current_cmd
        self.setpoint_pub.publish(setpoint)


def main(args=None):
    rclpy.init(args=args)
    node = OffboardControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
