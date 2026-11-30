#!/usr/bin/env python3
"""Master Full Mission Launch File for NIDAR AirMouse.

Launches all 5 ROS 2 Jazzy autonomy packages, static sensor transforms,
and 2D SLAM Toolbox concurrently with one command.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('airmouse_bringup')
    slam_params_file = os.path.join(bringup_dir, 'config', 'slam_params.yaml')

    # 1. Static Sensor Transforms (360 LiDAR, Camera, TF-Luna)
    drone_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'drone_tf.launch.py')
        )
    )

    # 2. Package 1: airmouse_px4 Nodes
    px4_state_node = Node(
        package='airmouse_px4',
        executable='px4_state_node',
        name='px4_state_node',
        output='screen'
    )
    offboard_node = Node(
        package='airmouse_px4',
        executable='offboard_control_node',
        name='offboard_control_node',
        output='screen'
    )
    vehicle_odom_node = Node(
        package='airmouse_px4',
        executable='vehicle_odometry_node',
        name='vehicle_odometry_node',
        output='screen'
    )

    # 3. Package 2: airmouse_perception Nodes (360 LiDAR + Camera + Rangefinder)
    camera_node = Node(
        package='airmouse_perception',
        executable='camera_driver_node',
        name='camera_driver_node',
        output='screen'
    )
    rangefinder_node = Node(
        package='airmouse_perception',
        executable='rangefinder_node',
        name='rangefinder_node',
        output='screen'
    )
    obstacle_detection_node = Node(
        package='airmouse_perception',
        executable='obstacle_detection_node',
        name='obstacle_detection_node',
        output='screen'
    )
    obstacle_fusion_node = Node(
        package='airmouse_perception',
        executable='obstacle_fusion_node',
        name='obstacle_fusion_node',
        output='screen'
    )
    survivor_detection_node = Node(
        package='airmouse_perception',
        executable='survivor_detection_node',
        name='survivor_detection_node',
        output='screen'
    )

    # 4. Package 3: airmouse_navigation Nodes
    mission_manager_node = Node(
        package='airmouse_navigation',
        executable='mission_manager_node',
        name='mission_manager_node',
        output='screen'
    )
    path_planning_node = Node(
        package='airmouse_navigation',
        executable='path_planning_node',
        name='path_planning_node',
        output='screen'
    )
    obstacle_avoidance_node = Node(
        package='airmouse_navigation',
        executable='obstacle_avoidance_node',
        name='obstacle_avoidance_node',
        output='screen'
    )

    # 5. Package 4: airmouse_gcs Nodes
    map_manager_node = Node(
        package='airmouse_gcs',
        executable='map_manager_node',
        name='map_manager_node',
        output='screen'
    )
    grid_exporter_node = Node(
        package='airmouse_gcs',
        executable='grid_exporter_node',
        name='grid_exporter_node',
        output='screen'
    )
    mission_status_node = Node(
        package='airmouse_gcs',
        executable='mission_status_node',
        name='mission_status_node',
        output='screen'
    )
    telemetry_node = Node(
        package='airmouse_gcs',
        executable='telemetry_node',
        name='telemetry_node',
        output='screen'
    )

    # 6. SLAM Toolbox: 360-degree LiDAR 2D Occupancy Grid Mapping
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file]
    )

    return LaunchDescription([
        drone_tf_launch,

        # PX4 communication
        px4_state_node,
        offboard_node,
        vehicle_odom_node,

        # Sensors & 360 LiDAR Perception
        camera_node,
        rangefinder_node,
        obstacle_detection_node,
        obstacle_fusion_node,
        survivor_detection_node,

        # Navigation & Planning
        mission_manager_node,
        path_planning_node,
        obstacle_avoidance_node,

        # Ground Control Station Streamers
        map_manager_node,
        grid_exporter_node,
        mission_status_node,
        telemetry_node,

        # 2D Mapping Engine
        slam_toolbox_node
    ])
