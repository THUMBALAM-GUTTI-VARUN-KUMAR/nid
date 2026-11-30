#!/usr/bin/env python3
"""360 LiDAR Obstacle Avoidance Node for NIDAR AirMouse.

Consumes 360-degree LiDAR sector clearances and waypoint headings to steer or stop
safely around partitions, dead ends, and walls in real time.
"""

import math
import json
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import String
from nav_msgs.msg import Odometry


class ObstacleAvoidanceNode(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        self.declare_parameter('stop_distance_m', 0.65)
        self.declare_parameter('slowdown_radius_m', 1.20)
        self.declare_parameter('cruise_speed_mps', 0.50)
        self.declare_parameter('slow_speed_mps', 0.20)
        self.declare_parameter('yaw_turn_rate_radps', 0.50)

        self.stop_dist = self.get_parameter('stop_distance_m').value
        self.slow_radius = self.get_parameter('slowdown_radius_m').value
        self.cruise_spd = self.get_parameter('cruise_speed_mps').value
        self.slow_spd = self.get_parameter('slow_speed_mps').value
        self.yaw_rate = self.get_parameter('yaw_turn_rate_radps').value

        self.target_wp = Point()
        self.target_wp.z = 1.2
        self.drone_pos = [0.0, 0.0, 1.2]
        self.safety_data = {
            'safe_to_navigate': True,
            'front_blocked': False,
            'front_slow': False,
            'action': 'PROCEED',
            'lidar_front_m': 5.0,
            'lidar_left_m': 5.0,
            'lidar_right_m': 5.0,
        }

        # Subscribers
        self.safety_sub = self.create_subscription(
            String, '/perception/safety_summary', self.safety_callback, 10
        )
        self.wp_sub = self.create_subscription(
            Point, '/navigation/waypoint', self.wp_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/vehicle_odometry', self.odom_callback, 10
        )

        # Publisher for safe velocity commands
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info('Obstacle Avoidance Node active (360 LiDAR sector avoidance).')

    def safety_callback(self, msg: String):
        try:
            self.safety_data = json.loads(msg.data)
        except Exception:
            pass

    def wp_callback(self, msg: Point):
        self.target_wp = msg

    def odom_callback(self, msg: Odometry):
        self.drone_pos[0] = msg.pose.pose.position.x
        self.drone_pos[1] = msg.pose.pose.position.y
        self.drone_pos[2] = msg.pose.pose.position.z

    def control_loop(self):
        cmd = Twist()

        # Altitude control: target 1.2m
        alt_err = self.target_wp.z - self.drone_pos[2]
        cmd.linear.z = max(-0.3, min(0.3, alt_err * 0.8))

        # Check 360 LiDAR safety flags
        action = self.safety_data.get('action', 'PROCEED')
        front_blocked = self.safety_data.get('front_blocked', False)
        front_slow = self.safety_data.get('front_slow', False)
        dist_left = self.safety_data.get('lidar_left_m', 5.0)
        dist_right = self.safety_data.get('lidar_right_m', 5.0)

        if action == 'EMERGENCY_STOP' or front_blocked:
            # Wall detected within 0.65m! Stop forward velocity and turn toward open side
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.angular.z = self.yaw_rate if dist_left > dist_right else -self.yaw_rate
        elif front_slow:
            # Wall ahead within 1.20m: slow down and bias steering away from nearest wall
            cmd.linear.x = self.slow_spd
            cmd.angular.z = (self.yaw_rate * 0.5) if dist_left > dist_right else -(self.yaw_rate * 0.5)
        else:
            # Clear path: navigate toward target waypoint
            dx = self.target_wp.x - self.drone_pos[0]
            dy = self.target_wp.y - self.drone_pos[1]
            dist = math.hypot(dx, dy)

            if dist > 0.3:
                target_heading = math.atan2(dy, dx)
                cmd.linear.x = min(self.cruise_spd, dist * 0.5)
                # Mild corrective yaw
                cmd.angular.z = max(-self.yaw_rate, min(self.yaw_rate, target_heading * 0.5))
            else:
                cmd.linear.x = 0.0
                cmd.linear.y = 0.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
