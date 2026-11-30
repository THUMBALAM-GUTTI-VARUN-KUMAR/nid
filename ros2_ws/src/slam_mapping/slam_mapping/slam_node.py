#!/usr/bin/env python3
"""ROS 2 Node: 360 LiDAR 2D Occupancy Grid Mapping, SLAM & TF Frames for NIDAR AirMouse.

Pure 360-degree LiDAR SLAM module (Zero Camera Required).

Subscribes:
  - /scan               (sensor_msgs/msg/LaserScan)       - 360 LD19 LiDAR
  - /vehicle_odometry   (nav_msgs/msg/Odometry)           - Drone odometry from Pixhawk / EKF2
  - /survivor_detections(std_msgs/msg/String)             - Survivor target georeferencing

Publishes:
  - /map                (nav_msgs/msg/OccupancyGrid)      - Continuous 2D Occupancy Grid
  - /slam/pose          (geometry_msgs/msg/PoseStamped)   - Estimated 2D/3D Drone Pose
  - /slam/trajectory    (nav_msgs/msg/Path)               - Flight Path History
  - /slam/status        (diagnostic_msgs/msg/DiagnosticStatus) - Mapping Engine Status
  - /survivor_markers   (visualization_msgs/msg/MarkerArray)   - 3D/2D Visual Survivor Pins
  - /tf                 (tf2_ros TransformBroadcaster)   - map -> base_link -> laser_link
"""

import math
import json
from typing import Optional, List
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, MapMetaData, Path, Odometry
from geometry_msgs.msg import PoseStamped, TransformStamped, Point, Quaternion
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String
import tf2_ros

from .occupancy_grid import OccupancyGrid2D


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert Euler angles to geometry_msgs Quaternion."""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


def quaternion_to_yaw(q: Quaternion) -> float:
    """Extract yaw heading from geometry_msgs Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class SlamMappingNode(Node):
    def __init__(self):
        super().__init__('slam_mapping_node')

        # 360-Degree LiDAR & Mapping Parameters
        self.declare_parameter('grid_resolution', 0.05)       # 5 cm per cell
        self.declare_parameter('grid_width_cells', 300)       # 15m x 15m arena coverage
        self.declare_parameter('grid_height_cells', 300)
        self.declare_parameter('max_laser_range', 12.0)
        self.declare_parameter('min_laser_range', 0.15)
        self.declare_parameter('map_publish_frequency_hz', 1.0)
        self.declare_parameter('map_frame_id', 'map')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('laser_frame_id', 'laser_link')
        self.declare_parameter('laser_offset_x', 0.12)
        self.declare_parameter('laser_offset_y', 0.00)
        self.declare_parameter('laser_offset_z', 0.26)

        grid_res = self.get_parameter('grid_resolution').value
        w_cells = self.get_parameter('grid_width_cells').value
        h_cells = self.get_parameter('grid_height_cells').value
        self.max_range = self.get_parameter('max_laser_range').value
        self.min_range = self.get_parameter('min_laser_range').value
        self.map_frame = self.get_parameter('map_frame_id').value
        self.base_frame = self.get_parameter('base_frame_id').value
        self.laser_frame = self.get_parameter('laser_frame_id').value
        self.laser_x = self.get_parameter('laser_offset_x').value
        self.laser_y = self.get_parameter('laser_offset_y').value
        self.laser_z = self.get_parameter('laser_offset_z').value

        self.get_logger().info(
            f'Initializing Pure 360 LiDAR SLAM & 2D Occupancy Mapping Node '
            f'(Resolution: {grid_res}m, Grid: {w_cells}x{h_cells}, Range: {self.max_range}m, Zero Camera Dependency)...'
        )

        # Core 2D Occupancy Grid Engine
        self.grid = OccupancyGrid2D(
            width_cells=w_cells,
            height_cells=h_cells,
            resolution_units=grid_res,
            origin_x=0.0,
            origin_z=0.0,
        )

        # Current estimated pose
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_z = 1.2
        self.pose_yaw = 0.0
        self.scan_count = 0

        # Subscribers
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/vehicle_odometry', self.odom_callback, 10
        )
        self.survivor_sub = self.create_subscription(
            String, '/survivor_detections', self.survivor_callback, 10
        )

        # Publishers
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 5)
        self.pose_pub = self.create_publisher(PoseStamped, '/slam/pose', 10)
        self.path_pub = self.create_publisher(Path, '/slam/trajectory', 10)
        self.status_pub = self.create_publisher(DiagnosticStatus, '/slam/status', 5)
        self.survivor_pub = self.create_publisher(MarkerArray, '/survivor_markers', 10)
        self.survivor_markers_msg = MarkerArray()

        # TF2 Broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Path History
        self.path_msg = Path()
        self.path_msg.header.frame_id = self.map_frame

        # Map publish timer (1.0 Hz)
        map_rate = self.get_parameter('map_publish_frequency_hz').value
        self.map_timer = self.create_timer(1.0 / max(0.1, map_rate), self.publish_map)

        self.get_logger().info('Pure LiDAR SLAM & 2D Mapping active. Subscribed to /scan and /vehicle_odometry.')

    def odom_callback(self, msg: Odometry):
        """Update estimated drone pose from Pixhawk / EKF2 odometry."""
        self.pose_x = msg.pose.pose.position.x
        self.pose_y = msg.pose.pose.position.y
        self.pose_z = msg.pose.pose.position.z
        self.pose_yaw = quaternion_to_yaw(msg.pose.pose.orientation)

    def scan_callback(self, msg: LaserScan):
        """Update 2D Occupancy Grid directly using 360-degree LiDAR rays and broadcast TFs."""
        if not msg.ranges:
            return

        self.scan_count += 1
        stamp = msg.header.stamp

        # 1. Update 2D Occupancy Grid with 360-degree laser scan
        ranges_arr = np.array(msg.ranges, dtype=np.float32)
        self.grid.add_laserscan(
            sensor_x=float(self.pose_x),
            sensor_z=float(self.pose_y),
            sensor_yaw=float(self.pose_yaw),
            ranges=ranges_arr,
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            range_min=max(self.min_range, float(msg.range_min)),
            range_max=min(self.max_range, float(msg.range_max)),
            subsample_step=1,
        )

        quat = euler_to_quaternion(0.0, 0.0, self.pose_yaw)

        # 2. Publish /slam/pose
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.map_frame
        pose_msg.pose.position.x = float(self.pose_x)
        pose_msg.pose.position.y = float(self.pose_y)
        pose_msg.pose.position.z = float(self.pose_z)
        pose_msg.pose.orientation = quat
        self.pose_pub.publish(pose_msg)

        # 3. Accumulate & Publish /slam/trajectory
        self.path_msg.header.stamp = stamp
        self.path_msg.poses.append(pose_msg)
        if len(self.path_msg.poses) > 1000:
            self.path_msg.poses.pop(0)
        self.path_pub.publish(self.path_msg)

        # 4. Broadcast TF Frame Tree (map -> base_link -> laser_link)
        t_base = TransformStamped()
        t_base.header.stamp = stamp
        t_base.header.frame_id = self.map_frame
        t_base.child_frame_id = self.base_frame
        t_base.transform.translation.x = float(self.pose_x)
        t_base.transform.translation.y = float(self.pose_y)
        t_base.transform.translation.z = float(self.pose_z)
        t_base.transform.rotation = quat
        self.tf_broadcaster.sendTransform(t_base)

        t_laser = TransformStamped()
        t_laser.header.stamp = stamp
        t_laser.header.frame_id = self.base_frame
        t_laser.child_frame_id = self.laser_frame
        t_laser.transform.translation.x = float(self.laser_x)
        t_laser.transform.translation.y = float(self.laser_y)
        t_laser.transform.translation.z = float(self.laser_z)
        t_laser.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t_laser)

        # 5. Publish Status
        diag = DiagnosticStatus()
        diag.name = "lidar_slam_2d_mapping"
        diag.hardware_id = "ld19_360_lidar"
        diag.level = DiagnosticStatus.OK
        diag.message = "360_LIDAR_MAPPING_OK"
        stats = self.grid.get_stats()
        diag.values = [
            KeyValue(key="scan_count", value=str(self.scan_count)),
            KeyValue(key="explored_pct", value=f"{stats['explored_percentage']:.2f}%"),
            KeyValue(key="free_cells", value=str(stats['free_cells'])),
            KeyValue(key="occupied_cells", value=str(stats['occupied_cells'])),
            KeyValue(key="camera_dependency", value="NONE (Zero Camera Required)"),
        ]
        self.status_pub.publish(diag)

    def survivor_callback(self, msg: String):
        """Pin survivor coordinates onto 2D occupancy grid and publish RViz markers."""
        try:
            data = json.loads(msg.data)
            det_id = str(data.get("id", "survivor_01"))
            depth = float(data.get("depth", 2.0))
            confidence = float(data.get("confidence", 0.90))

            # Project forward along drone's heading
            sx = self.pose_x + depth * math.cos(self.pose_yaw)
            sy = self.pose_y + depth * math.sin(self.pose_yaw)

            # Pin onto 2D occupancy grid
            self.grid.pin_survivor(sx, sy)

            now = self.get_clock().now().to_msg()
            m_id = len(self.survivor_markers_msg.markers)

            # 3D Red Beacon Cylinder
            marker = Marker()
            marker.header.stamp = now
            marker.header.frame_id = self.map_frame
            marker.ns = "survivor_beacons"
            marker.id = m_id
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = float(sx)
            marker.pose.position.y = float(sy)
            marker.pose.position.z = 0.35
            marker.scale.x = 0.5
            marker.scale.y = 0.5
            marker.scale.z = 0.7
            marker.color.r = 1.0
            marker.color.g = 0.1
            marker.color.b = 0.1
            marker.color.a = 0.9

            # Label Marker
            label = Marker()
            label.header.stamp = now
            label.header.frame_id = self.map_frame
            label.ns = "survivor_labels"
            label.id = m_id + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(sx)
            label.pose.position.y = float(sy)
            label.pose.position.z = 0.95
            label.scale.z = 0.3
            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0
            label.text = f"{det_id} ({confidence*100:.0f}%)"

            self.survivor_markers_msg.markers.append(marker)
            self.survivor_markers_msg.markers.append(label)
            self.survivor_pub.publish(self.survivor_markers_msg)

            self.get_logger().info(f"SURVIVOR PINNED: {det_id} at (X={sx:.2f}m, Y={sy:.2f}m) on 2D map.")
        except Exception as e:
            self.get_logger().error(f"Failed to process survivor pin: {e}")

    def publish_map(self):
        """Publish /map OccupancyGrid message (5 cm resolution)."""
        stats = self.grid.get_stats()
        if stats["explored_percentage"] < 0.01:
            return

        map_msg = OccupancyGrid()
        map_msg.header.stamp = self.get_clock().now().to_msg()
        map_msg.header.frame_id = self.map_frame

        meta = MapMetaData()
        meta.resolution = float(self.grid.resolution)
        meta.width = int(self.grid.width_cells)
        meta.height = int(self.grid.height_cells)

        meta.origin.position.x = float(self.grid.origin_x - (self.grid.width_cells / 2.0) * self.grid.resolution)
        meta.origin.position.y = float(self.grid.origin_z - (self.grid.height_cells / 2.0) * self.grid.resolution)
        meta.origin.position.z = 0.0
        meta.origin.orientation.w = 1.0

        map_msg.info = meta
        map_msg.data = self.grid.grid.flatten().tolist()
        self.map_pub.publish(map_msg)

        if self.survivor_markers_msg.markers:
            now = self.get_clock().now().to_msg()
            for m in self.survivor_markers_msg.markers:
                m.header.stamp = now
            self.survivor_pub.publish(self.survivor_markers_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlamMappingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
