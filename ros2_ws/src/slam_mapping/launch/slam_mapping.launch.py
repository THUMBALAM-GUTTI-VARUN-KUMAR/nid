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

    # Arguments
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='false', description='Launch RViz2')
    launch_video_arg = DeclareLaunchArgument('launch_video', default_value='true', description='Launch video publisher node')
    video_source_arg = DeclareLaunchArgument('video_source', default_value='data/indoor_test.mp4', description='Video source')

    # SLAM Node
    slam_node = Node(
        package='slam_mapping',
        executable='slam_node',
        name='slam_mapping_node',
        output='screen',
        parameters=[{
            'fx': 500.0,
            'fy': 500.0,
            'cx': 320.0,
            'cy': 180.0,
            'max_features': 150,
            'min_features': 60,
            'grid_resolution': 0.35,
            'step_scale': 0.05,
            'map_publish_frequency_hz': 1.0,
        }],
    )

    # Video Publisher Node (for testing)
    video_node = Node(
        package='slam_mapping',
        executable='video_publisher',
        name='video_publisher_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_video')),
        parameters=[{
            'video_source': LaunchConfiguration('video_source'),
            'fps': 30.0,
            'loop': True,
        }],
    )

    # RViz2 Node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        use_rviz_arg,
        launch_video_arg,
        video_source_arg,
        slam_node,
        video_node,
        rviz_node,
    ])
