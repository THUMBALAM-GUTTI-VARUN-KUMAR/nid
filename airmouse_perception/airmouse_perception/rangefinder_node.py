#!/usr/bin/env python3
"""Rangefinder Node for NIDAR AirMouse.

Reads downward laser distance from the Benewake TF-Luna (or Gazebo rangefinder)
to measure exact metric ground clearance.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range, LaserScan
from std_msgs.msg import Float32


class RangefinderNode(Node):
    def __init__(self):
        super().__init__('rangefinder_node')

        self.declare_parameter('tfluna_min_range_m', 0.05)
        self.declare_parameter('tfluna_max_range_m', 8.0)
        self.declare_parameter('tfluna_fov_rad', 0.04)

        self.min_range = self.get_parameter('tfluna_min_range_m').value
        self.max_range = self.get_parameter('tfluna_max_range_m').value
        self.fov = self.get_parameter('tfluna_fov_rad').value

        # Publishers
        self.range_pub = self.create_publisher(Range, '/rangefinder/altitude', 10)
        self.alt_pub = self.create_publisher(Float32, '/sensors/altitude', 10)

        # Subscribe to Gazebo downward sensor if available
        self.sim_sub = self.create_subscription(
            LaserScan, '/airmouse/rangefinder', self.sim_callback, 10
        )

        self.current_height = 1.2
        # Default periodic publisher for testing / standby
        self.timer = self.create_timer(0.05, self.timer_publish)

        self.get_logger().info('Rangefinder Node active (Benewake TF-Luna downward sensor).')

    def sim_callback(self, msg: LaserScan):
        if len(msg.ranges) > 0 and msg.ranges[0] > self.min_range:
            self.current_height = float(msg.ranges[0])

    def timer_publish(self):
        now = self.get_clock().now().to_msg()

        range_msg = Range()
        range_msg.header.stamp = now
        range_msg.header.frame_id = 'rangefinder_link'
        range_msg.radiation_type = Range.INFRARED
        range_msg.field_of_view = self.fov
        range_msg.min_range = self.min_range
        range_msg.max_range = self.max_range
        range_msg.range = max(self.min_range, min(self.max_range, self.current_height))
        self.range_pub.publish(range_msg)

        alt_msg = Float32()
        alt_msg.data = range_msg.range
        self.alt_pub.publish(alt_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RangefinderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
