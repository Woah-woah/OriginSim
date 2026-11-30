"""Publish the manually adjustable map to odom transform."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Load the transform publisher with an explicit clock configuration."""
    params = os.path.join(
        get_package_share_directory('modify_map_to_odom'), 'config', 'config.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')

    container = ComposableNodeContainer(
        name='modify_map_to_odom_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='modify_map_to_odom',
                plugin='modify_map_to_odom::ModifyMapToOdom',
                name='modify_map_to_odom_node',
                parameters=[params, {
                    'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                }]),
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the simulation /clock for TF timestamps'),
        container,
    ])
