#!/usr/bin/env python3
"""Static TF Transform Broadcaster Launch File for NIDAR AirMouse.

Publishes fixed mounting offsets between drone center (base_link),
360-degree LD19 LiDAR (laser_link), camera (camera_link), and rangefinder (rangefinder_link).
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # 1. 360-degree LD19 LiDAR: [x=0.12, y=0.0, z=0.26, roll=0, pitch=0, yaw=0]
    tf_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_laser',
        arguments=['--x', '0.12', '--y', '0.0', '--z', '0.26',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_link']
    )

    # 2. Forward Survivor Detection Camera: [x=0.12, y=0.0, z=0.02, roll=0, pitch=0, yaw=0]
    tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_camera',
        arguments=['--x', '0.12', '--y', '0.0', '--z', '0.02',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'camera_link']
    )

    # 3. Downward Benewake TF-Luna Rangefinder: [x=0.0, y=0.0, z=-0.03, pitch=1.5708]
    tf_rangefinder = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_rangefinder',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '-0.03',
                   '--roll', '0.0', '--pitch', '1.570796', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'rangefinder_link']
    )

    return LaunchDescription([
        tf_lidar,
        tf_camera,
        tf_rangefinder
    ])
