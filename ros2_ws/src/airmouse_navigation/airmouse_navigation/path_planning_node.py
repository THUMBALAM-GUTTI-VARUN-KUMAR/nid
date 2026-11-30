#!/usr/bin/env python3
"""Path Planning Node for NIDAR AirMouse.

Generates exploration waypoints through unvisited maze rooms and computes
the return route to the entrance/exit portal at (0.5, 0.0).
"""

import json
from typing import List, Tuple
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import String
from nav_msgs.msg import Odometry


class PathPlanningNode(Node):
    # Exploration room waypoints in the 15x15m maze
    EXPLORATION_WAYPOINTS: List[Tuple[float, float, float]] = [
        (0.5, 1.5, 1.2),    # Corridor entry
        (2.0, 2.0, 1.2),    # Room S1
        (5.0, 2.0, 1.2),    # Mid corridor
        (7.0, 1.0, 1.2),    # Room S2
        (10.0, 2.0, 1.2),   # East corridor
        (12.0, 2.0, 1.2),   # Room S3
        (12.0, 6.0, 1.2),   # East north corridor
        (8.0, 8.0, 1.2),    # Center Room S5
        (2.0, 9.0, 1.2),    # West Room S4
        (13.0, 10.0, 1.2),  # East Room S6
        (7.0, 13.0, 1.2),   # North corridor
    ]

    RETURN_WAYPOINT: Tuple[float, float, float] = (0.5, 0.2, 1.0)  # Entrance Portal

    def __init__(self):
        super().__init__('path_planning_node')

        self.current_wp_idx = 0
        self.mission_state = 'INIT'
        self.drone_pos = [0.0, 0.0, 0.0]

        # Subscribers
        self.state_sub = self.create_subscription(
            String, '/mission/state', self.state_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/vehicle_odometry', self.odom_callback, 10
        )

        # Publisher
        self.wp_pub = self.create_publisher(Point, '/navigation/waypoint', 10)
        self.timer = self.create_timer(0.5, self.publish_waypoint)

        self.get_logger().info('Path Planning Node active (11 exploration zones + Exit Route).')

    def state_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.mission_state = data.get('state', 'INIT')
        except Exception:
            pass

    def odom_callback(self, msg: Odometry):
        self.drone_pos[0] = msg.pose.pose.position.x
        self.drone_pos[1] = msg.pose.pose.position.y
        self.drone_pos[2] = msg.pose.pose.position.z

    def publish_waypoint(self):
        if self.mission_state in ['INIT', 'LAND', 'COMPLETED']:
            return

        pt = Point()
        if self.mission_state == 'RETURN_EXIT':
            pt.x, pt.y, pt.z = self.RETURN_WAYPOINT
        else:
            # Check if current waypoint reached (within 0.8m)
            target = self.EXPLORATION_WAYPOINTS[self.current_wp_idx]
            dist = ((self.drone_pos[0] - target[0])**2 + (self.drone_pos[1] - target[1])**2)**0.5
            if dist < 0.8 and self.current_wp_idx < len(self.EXPLORATION_WAYPOINTS) - 1:
                self.current_wp_idx += 1
                self.get_logger().info(f'Reached waypoint. Advancing to WP #{self.current_wp_idx+1}.')
            pt.x, pt.y, pt.z = self.EXPLORATION_WAYPOINTS[self.current_wp_idx]

        self.wp_pub.publish(pt)


def main(args=None):
    rclpy.init(args=args)
    node = PathPlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
