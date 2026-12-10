from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(__file__).resolve().parent.parent
    default_params = package_share / 'config' / 'two_point_cycle.yaml'

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=str(default_params),
            description='Path to the two-point cycle parameter YAML file'),
        Node(
            package='nav2_waypoint_cycle',
            executable='nav2_waypoint_cycle',
            name='nav2_waypoint_cycle',
            output='screen',
            parameters=[LaunchConfiguration('params_file')]),
    ])
