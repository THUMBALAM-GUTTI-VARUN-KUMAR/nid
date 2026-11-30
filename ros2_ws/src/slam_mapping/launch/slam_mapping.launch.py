#!/usr/bin/env python3
"""Launch pure 360 LiDAR 2D Occupancy Grid Mapping & SLAM Node (Zero Camera Required)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition


def generate_launch_description():
    pkg_share = get_package_share_directory('slam_mapping')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'slam_view.rviz')
    config_file = os.path.join(pkg_share, 'config', 'slam_params.yaml')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='false', description='Launch RViz2 Visualizer'
    )

    # Pure 360 LiDAR 2D Mapping & SLAM Node
    slam_node = Node(
        package='slam_mapping',
        executable='slam_node',
        name='slam_mapping_node',
        output='screen',
        parameters=[config_file] if os.path.exists(config_file) else [{
            'grid_resolution': 0.05,
            'grid_width_cells': 300,
            'grid_height_cells': 300,
            'max_laser_range': 12.0,
            'min_laser_range': 0.15,
            'map_publish_frequency_hz': 1.0,
            'map_frame_id': 'map',
            'base_frame_id': 'base_link',
            'laser_frame_id': 'laser_link',
            'laser_offset_x': 0.12,
            'laser_offset_y': 0.00,
            'laser_offset_z': 0.26,
        }]
    )

    # Optional RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        use_rviz_arg,
        slam_node,
        rviz_node,
    ])
