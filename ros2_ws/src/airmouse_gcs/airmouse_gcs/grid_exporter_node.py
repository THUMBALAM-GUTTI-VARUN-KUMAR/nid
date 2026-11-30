#!/usr/bin/env python3
"""Grid Exporter Node for NIDAR AirMouse.

Subscribes to the raw SLAM 2D occupancy grid from slam_toolbox and throttles
the broadcast rate to 2 Hz to prevent Wi-Fi bandwidth choking to the Ground Station.
"""

from typing import Optional
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid


class GridExporterNode(Node):
    def __init__(self):
        super().__init__('grid_exporter_node')

        self.last_grid: Optional[OccupancyGrid] = None

        # Subscribe to full SLAM map from slam_toolbox
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10
        )

        # Throttled 2 Hz publisher to GCS
        self.throttled_pub = self.create_publisher(
            OccupancyGrid, '/gcs/throttled_map', 5
        )
        self.timer = self.create_timer(0.5, self.timer_publish)  # 2 Hz

        self.get_logger().info('Grid Exporter Node active (2 Hz bandwidth-friendly map stream).')

    def map_callback(self, msg: OccupancyGrid):
        self.last_grid = msg

    def timer_publish(self):
        if self.last_grid is not None:
            self.throttled_pub.publish(self.last_grid)


def main(args=None):
    rclpy.init(args=args)
    node = GridExporterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
