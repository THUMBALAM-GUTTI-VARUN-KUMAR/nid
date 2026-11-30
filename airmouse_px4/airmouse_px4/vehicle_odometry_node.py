#!/usr/bin/env python3
"""Vehicle Odometry Node for NIDAR AirMouse.

Reads the drone's fused position, heading, and velocity from PX4's EKF2 state estimator
and publishes standardized nav_msgs/Odometry and TF2 transform.
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
import tf2_ros


class VehicleOdometryNode(Node):
    def __init__(self):
        super().__init__('vehicle_odometry_node')

        # Subscribes to PX4 EKF2 odometry
        self.odom_sub = self.create_subscription(
            Odometry, '/fmu/out/vehicle_odometry', self.odom_callback, 10
        )

        # Re-publishes standardized odometry for navigation and SLAM
        self.odom_pub = self.create_publisher(Odometry, '/vehicle_odometry', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info('Vehicle Odometry Node active (fusing PX4 EKF2 state).')

    def odom_callback(self, msg: Odometry):
        # Forward odometry
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        self.odom_pub.publish(msg)

        # Broadcast odom -> base_link TF
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = VehicleOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
