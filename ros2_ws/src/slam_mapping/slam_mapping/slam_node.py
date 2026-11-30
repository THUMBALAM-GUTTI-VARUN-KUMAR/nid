#!/usr/bin/env python3
"""ROS 2 Node: Visual SLAM and 2D Occupancy Mapping for NIDAR AirMouse.

Subscribes:
  - /camera/image_raw (sensor_msgs/msg/Image)
  - /imu/data         (sensor_msgs/msg/Imu) [Optional]

Publishes:
  - /visual_slam/pose       (geometry_msgs/msg/PoseStamped)
  - /visual_slam/trajectory (nav_msgs/msg/Path)
  - /map                    (nav_msgs/msg/OccupancyGrid)
  - /visual_slam/status     (diagnostic_msgs/msg/DiagnosticStatus)
  - /tf                     (tf2_ros TransformBroadcaster: map -> base_link)
"""

import sys
import os
import math
from typing import Optional, List
import numpy as np

# Ensure parent nidar repo is on path to import core slam_mapping engine
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import json
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Point, Quaternion
from nav_msgs.msg import Path, OccupancyGrid, MapMetaData
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
import tf2_ros
import cv2

try:
    from .visual_slam import VisualSLAM
except ImportError:
    from slam_mapping.visual_slam import VisualSLAM


def rotation_matrix_to_quaternion(R: np.ndarray) -> Quaternion:
    """Convert a 3x3 rotation matrix to geometry_msgs Quaternion."""
    trace = np.trace(R)
    q = Quaternion()
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q.w = 0.25 * s
        q.x = (R[2, 1] - R[1, 2]) / s
        q.y = (R[0, 2] - R[2, 0]) / s
        q.z = (R[1, 0] - R[0, 1]) / s
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q.w = (R[2, 1] - R[1, 2]) / s
        q.x = 0.25 * s
        q.y = (R[0, 1] + R[1, 0]) / s
        q.z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q.w = (R[0, 2] - R[2, 0]) / s
        q.x = (R[0, 1] + R[1, 0]) / s
        q.y = 0.25 * s
        q.z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q.w = (R[1, 0] - R[0, 1]) / s
        q.x = (R[0, 2] + R[2, 0]) / s
        q.y = (R[1, 2] + R[2, 1]) / s
        q.z = 0.25 * s
    return q


class SlamMappingNode(Node):
    """ROS 2 Node for Visual SLAM and 2D Occupancy Mapping."""

    def __init__(self):
        super().__init__('slam_mapping_node')

        # Declare ROS 2 Parameters
        self.declare_parameter('fx', 500.0)
        self.declare_parameter('fy', 500.0)
        self.declare_parameter('cx', 320.0)
        self.declare_parameter('cy', 180.0)
        self.declare_parameter('max_features', 150)
        self.declare_parameter('min_features', 60)
        self.declare_parameter('grid_resolution', 0.35)
        self.declare_parameter('step_scale', 0.05)
        self.declare_parameter('map_publish_frequency_hz', 1.0)
        self.declare_parameter('map_frame_id', 'map')
        self.declare_parameter('base_frame_id', 'base_link')

        fx = self.get_parameter('fx').value
        fy = self.get_parameter('fy').value
        cx = self.get_parameter('cx').value
        cy = self.get_parameter('cy').value
        max_feat = self.get_parameter('max_features').value
        min_feat = self.get_parameter('min_features').value
        grid_res = self.get_parameter('grid_resolution').value
        step_scale = self.get_parameter('step_scale').value
        self.map_frame = self.get_parameter('map_frame_id').value
        self.base_frame = self.get_parameter('base_frame_id').value

        self.get_logger().info(f'Initializing Visual SLAM Engine (CPU-optimized, step_scale={step_scale}m/frame, features={max_feat})...')
        self.slam = VisualSLAM(
            fx=fx, fy=fy, cx=cx, cy=cy,
            max_features=max_feat,
            min_features=min_feat,
            grid_resolution=grid_res,
            step_scale=step_scale,
        )

        self.frame_count = 0
        self.is_processing = False

        # Subscribers (Standard Reliable QoS for instant endpoint matching)
        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10
        )

        # 360-degree LiDAR Subscriber (/scan) for continuous 2D Occupancy Grid Mapping
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        # Publishers
        self.pose_pub = self.create_publisher(PoseStamped, '/visual_slam/pose', 10)
        self.path_pub = self.create_publisher(Path, '/visual_slam/trajectory', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 5)
        self.status_pub = self.create_publisher(DiagnosticStatus, '/visual_slam/status', 5)

        # Survivor Detection & 3D Markers (Phase 6 Interface for Raksha)
        self.survivor_sub = self.create_subscription(
            String, '/survivor_detections', self.survivor_callback, 10
        )
        self.survivor_pub = self.create_publisher(
            MarkerArray, '/survivor_markers', 10
        )
        self.survivor_markers_msg = MarkerArray()

        # TF2 Broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Trajectory Path accumulator
        self.path_msg = Path()
        self.path_msg.header.frame_id = self.map_frame

        # Map publisher timer
        map_rate = self.get_parameter('map_publish_frequency_hz').value
        self.map_timer = self.create_timer(1.0 / max(0.1, map_rate), self.publish_map)

        self.get_logger().info('slam_mapping_node active and ready. Subscribed to /camera/image_raw and /survivor_detections.')

    def imu_callback(self, msg: Imu):
        """Optional IMU callback."""
        # Recorded for future Visual-Inertial fusion
        pass

    def scan_callback(self, msg: LaserScan):
        """Update 2D Occupancy Grid directly using 360-degree LD19 LiDAR laser ranges."""
        if not msg.ranges:
            return

        current_pos = self.slam.vo.get_current_position()
        cam_x, _, cam_z = current_pos
        yaw = math.atan2(self.slam.vo.R_wc[0, 2], self.slam.vo.R_wc[2, 2])

        ranges_arr = np.array(msg.ranges, dtype=np.float32)
        grid_obj = self.slam.global_map.occupancy_grid
        grid_obj.add_laserscan(
            sensor_x=float(cam_x),
            sensor_z=float(cam_z),
            sensor_yaw=float(yaw),
            ranges=ranges_arr,
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            range_min=float(msg.range_min),
            range_max=min(12.0, float(msg.range_max)),
            subsample_step=2,
        )

    def image_callback(self, msg: Image):
        """Process incoming raw camera frames with non-blocking frame drop for high FPS."""
        if self.is_processing:
            return  # Drop incoming frame while worker is busy to prevent latency buildup

        self.is_processing = True
        try:
            self.frame_count += 1
            timestamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

            # Direct buffer conversion to numpy BGR
            h, w = msg.height, msg.width
            if msg.encoding in ['bgr8', 'rgb8']:
                frame_raw = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                frame_bgr = frame_raw if msg.encoding == 'bgr8' else cv2.cvtColor(frame_raw, cv2.COLOR_RGB2BGR)
            elif msg.encoding == 'mono8':
                gray = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w))
                frame_bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            else:
                try:
                    frame_bgr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
                except Exception as e:
                    self.get_logger().error(f"Image decode error: {e}")
                    return

            # Process through SLAM pipeline
            success, inlier_mask, status, metrics = self.slam.process_frame(
                frame_bgr, self.frame_count, timestamp_sec
            )

            pos_rel = metrics["position"]
            R_wc = self.slam.vo.R_wc

            # Standard ROS FLU frame:
            # Camera +Z (Forward) -> ROS +X
            # Camera +X (Right)   -> ROS -Y
            # Camera +Y (Down)    -> ROS -Z
            x_ros = pos_rel[2]
            y_ros = -pos_rel[0]
            z_ros = -pos_rel[1]

            # Convert rotation matrix to ROS frame and orientation quaternion
            R_ros = np.array([
                [R_wc[2, 2], -R_wc[0, 2], -R_wc[1, 2]],
                [-R_wc[2, 0], R_wc[0, 0], R_wc[1, 0]],
                [-R_wc[2, 1], R_wc[0, 1], R_wc[1, 1]],
            ])
            quat = rotation_matrix_to_quaternion(R_ros)

            # 1. Publish /visual_slam/pose
            pose_msg = PoseStamped()
            pose_msg.header.stamp = msg.header.stamp
            pose_msg.header.frame_id = self.map_frame
            pose_msg.pose.position.x = float(x_ros)
            pose_msg.pose.position.y = float(y_ros)
            pose_msg.pose.position.z = float(z_ros)
            pose_msg.pose.orientation = quat
            self.pose_pub.publish(pose_msg)

            # 2. Accumulate & Publish /visual_slam/trajectory
            self.path_msg.header.stamp = msg.header.stamp
            self.path_msg.poses.append(pose_msg)
            if len(self.path_msg.poses) > 500:
                self.path_msg.poses.pop(0)
            self.path_pub.publish(self.path_msg)

            # 3. Broadcast TF transforms (map -> base_link -> laser_link, camera_link)
            tf_msg = TransformStamped()
            tf_msg.header.stamp = msg.header.stamp
            tf_msg.header.frame_id = self.map_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = float(x_ros)
            tf_msg.transform.translation.y = float(y_ros)
            tf_msg.transform.translation.z = float(z_ros)
            tf_msg.transform.rotation = quat
            self.tf_broadcaster.sendTransform(tf_msg)

            # Static sensor transforms relative to base_link
            tf_laser = TransformStamped()
            tf_laser.header.stamp = msg.header.stamp
            tf_laser.header.frame_id = self.base_frame
            tf_laser.child_frame_id = "laser_link"
            tf_laser.transform.translation.x = 0.12
            tf_laser.transform.translation.y = 0.00
            tf_laser.transform.translation.z = 0.26
            tf_laser.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(tf_laser)

            tf_cam = TransformStamped()
            tf_cam.header.stamp = msg.header.stamp
            tf_cam.header.frame_id = self.base_frame
            tf_cam.child_frame_id = "camera_link"
            tf_cam.transform.translation.x = 0.12
            tf_cam.transform.translation.y = 0.00
            tf_cam.transform.translation.z = 0.02
            tf_cam.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(tf_cam)

            # 4. Publish /visual_slam/status
            diag = DiagnosticStatus()
            diag.name = "visual_slam"
            diag.hardware_id = "drone_monocular_camera"
            if "OK" in status:
                diag.level = DiagnosticStatus.OK
            elif "STATIONARY" in status or "REPLENISHED" in status:
                diag.level = DiagnosticStatus.WARN
            else:
                diag.level = DiagnosticStatus.ERROR
            diag.message = status
            diag.values = [
                KeyValue(key="inliers", value=str(metrics["inliers"])),
                KeyValue(key="features", value=str(metrics["num_features"])),
                KeyValue(key="keyframes", value=str(metrics["total_keyframes"])),
                KeyValue(key="landmarks_3d", value=str(metrics["total_3d_landmarks"])),
                KeyValue(key="grid_explored_pct", value=f"{metrics['grid_explored_pct']:.1f}%"),
            ]
            self.status_pub.publish(diag)
        finally:
            self.is_processing = False

    def survivor_callback(self, msg: String):
        """Process incoming survivor detections from Raksha's detector module (Phase 6)."""
        try:
            data = json.loads(msg.data)
            det_id = str(data.get("id", f"survivor_{len(self.survivor_markers_msg.markers)//2 + 1}"))
            bbox = tuple(data.get("bbox", [100, 100, 200, 200]))
            confidence = float(data.get("confidence", 0.90))
            depth = data.get("depth", None)

            current_pos = self.slam.vo.get_current_position()
            camera_pose = {
                "x": current_pos[0],
                "y": current_pos[1],
                "z": current_pos[2],
                "R": self.slam.vo.R_wc,
                "t": self.slam.vo.t_wc,
            }

            record = self.slam.global_map.register_survivor_detection(
                detection_id=det_id,
                bbox=bbox,
                confidence=confidence,
                timestamp=self.get_clock().now().nanoseconds * 1e-9,
                camera_pose=camera_pose,
                estimated_depth_rel=depth,
            )

            # Convert 3D world position to ROS FLU frame
            s_pos = record["survivor_3d_position"]
            x_ros = s_pos[2]
            y_ros = -s_pos[0]
            z_ros = -s_pos[1]

            m_id = len(self.survivor_markers_msg.markers)

            # 1. 3D Beacon Sphere Marker (Bright Red)
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = self.map_frame
            marker.ns = "survivor_beacons"
            marker.id = m_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(x_ros)
            marker.pose.position.y = float(y_ros)
            marker.pose.position.z = float(z_ros)
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.4
            marker.scale.y = 0.4
            marker.scale.z = 0.4
            marker.color.r = 1.0
            marker.color.g = 0.05
            marker.color.b = 0.05
            marker.color.a = 0.95

            # 2. Text Label Marker (Floating Above Beacon)
            label = Marker()
            label.header.stamp = marker.header.stamp
            label.header.frame_id = self.map_frame
            label.ns = "survivor_labels"
            label.id = m_id + 1000
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(x_ros)
            label.pose.position.y = float(y_ros)
            label.pose.position.z = float(z_ros) + 0.45
            label.pose.orientation.w = 1.0
            label.scale.z = 0.28  # Font size
            label.color.r = 1.0
            label.color.g = 0.95
            label.color.b = 0.1
            label.color.a = 1.0
            label.text = f"SURVIVOR [{det_id} | {int(confidence*100)}%]"

            self.survivor_markers_msg.markers.append(marker)
            self.survivor_markers_msg.markers.append(label)
            self.survivor_pub.publish(self.survivor_markers_msg)

            self.get_logger().info(
                f"🚨 SURVIVOR LOCALIZED: {det_id} @ (X={x_ros:+.2f}m, Y={y_ros:+.2f}m, Z={z_ros:+.2f}m) Conf: {confidence*100:.0f}%"
            )
        except Exception as e:
            self.get_logger().error(f"Failed to process survivor detection: {e}")

    def publish_map(self):
        """Publish /map OccupancyGrid message."""
        grid_obj = self.slam.global_map.occupancy_grid
        stats = grid_obj.get_stats()

        # Do not publish empty maps before mapping starts
        if stats["explored_percentage"] < 0.05:
            return

        map_msg = OccupancyGrid()
        map_msg.header.stamp = self.get_clock().now().to_msg()
        map_msg.header.frame_id = self.map_frame

        meta = MapMetaData()
        meta.resolution = float(grid_obj.resolution)
        meta.width = int(grid_obj.width_cells)
        meta.height = int(grid_obj.height_cells)

        # Bottom-left world origin of the grid
        meta.origin.position.x = float(grid_obj.origin_z - (grid_obj.height_cells / 2.0) * grid_obj.resolution)
        meta.origin.position.y = float(-(grid_obj.origin_x + (grid_obj.width_cells / 2.0) * grid_obj.resolution))
        meta.origin.position.z = 0.0
        meta.origin.orientation.w = 1.0

        map_msg.info = meta
        # Fast C-level buffer export to int8 list
        map_msg.data = grid_obj.grid.flatten().tolist()

        self.map_pub.publish(map_msg)

        # Periodically republish survivor markers for late-joining RViz2 clients
        if self.survivor_markers_msg.markers:
            now_stamp = self.get_clock().now().to_msg()
            for m in self.survivor_markers_msg.markers:
                m.header.stamp = now_stamp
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
