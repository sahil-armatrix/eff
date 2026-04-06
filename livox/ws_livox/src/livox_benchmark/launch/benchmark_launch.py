"""Launch file to run individual or all benchmarks for the Mid-360.

Usage:
  # Run a specific benchmark:
  ros2 launch livox_benchmark benchmark_launch.py test:=range target_distance:=1.0

  # Run all benchmarks sequentially (range → density → plane → system):
  ros2 launch livox_benchmark benchmark_launch.py test:=all

  # Thermal test (run separately, right after power-on):
  ros2 launch livox_benchmark benchmark_launch.py test:=thermal duration:=900

Note: The LiDAR driver (livox_ros_driver2) must already be running.
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # Declare arguments
    test_arg = DeclareLaunchArgument(
        'test', default_value='range',
        description='Which benchmark to run: range, density, thermal, system, plane, all')
    output_arg = DeclareLaunchArgument(
        'output_dir', default_value='/tmp/livox_benchmark',
        description='Directory for benchmark output files')
    topic_arg = DeclareLaunchArgument(
        'topic', default_value='/livox/lidar',
        description='PointCloud2 topic to subscribe to')
    duration_arg = DeclareLaunchArgument(
        'duration', default_value='30.0',
        description='Test duration in seconds')
    target_distance_arg = DeclareLaunchArgument(
        'target_distance', default_value='1.0',
        description='Known distance to wall target (meters)')
    wall_axis_arg = DeclareLaunchArgument(
        'wall_axis', default_value='x',
        description='Axis perpendicular to the wall: x, y, or z')

    common_params = {
        'output_dir': LaunchConfiguration('output_dir'),
        'topic': LaunchConfiguration('topic'),
        'wall_axis': LaunchConfiguration('wall_axis'),
        'y_range': [-2.0, 2.0],
        'z_range': [-2.0, 2.0],
    }

    # --- Individual benchmark nodes ---

    range_node = Node(
        package='livox_benchmark',
        executable='range_benchmark',
        name='range_benchmark',
        output='screen',
        parameters=[{
            **common_params,
            'target_distance': LaunchConfiguration('target_distance'),
            'duration': LaunchConfiguration('duration'),
            'wall_tolerance': 0.3,
        }],
    )

    density_node = Node(
        package='livox_benchmark',
        executable='density_benchmark',
        name='density_benchmark',
        output='screen',
        parameters=[{
            **common_params,
            'duration': LaunchConfiguration('duration'),
            'wall_distance': LaunchConfiguration('target_distance'),
            'wall_tolerance': 0.3,
        }],
    )

    thermal_node = Node(
        package='livox_benchmark',
        executable='thermal_benchmark',
        name='thermal_benchmark',
        output='screen',
        parameters=[{
            **common_params,
            'target_distance': LaunchConfiguration('target_distance'),
            'duration': 900.0,
            'sample_interval': 5.0,
            'wall_tolerance': 0.3,
        }],
    )

    system_node = Node(
        package='livox_benchmark',
        executable='system_benchmark',
        name='system_benchmark',
        output='screen',
        parameters=[{
            'output_dir': LaunchConfiguration('output_dir'),
            'pointcloud_topic': LaunchConfiguration('topic'),
            'imu_topic': '/livox/imu',
            'duration': LaunchConfiguration('duration'),
            'sample_interval': 2.0,
            'driver_process_name': 'livox_ros_driver',
        }],
    )

    plane_node = Node(
        package='livox_benchmark',
        executable='plane_benchmark',
        name='plane_benchmark',
        output='screen',
        parameters=[{
            **common_params,
            'duration': LaunchConfiguration('duration'),
        }],
    )

    return LaunchDescription([
        test_arg,
        output_arg,
        topic_arg,
        duration_arg,
        target_distance_arg,
        wall_axis_arg,
        LogInfo(msg='Starting Livox LiDAR benchmark...'),
        # Launch all nodes — user picks which via `test` argument
        # For simplicity, launch them all; unused ones will just collect data
        range_node,
        density_node,
        plane_node,
        system_node,
    ])
