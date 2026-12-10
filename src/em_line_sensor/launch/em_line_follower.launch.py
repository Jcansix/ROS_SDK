from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('search_when_lost', default_value='false'),
        DeclareLaunchArgument('lost_search_angular_z', default_value='0.25'),
        DeclareLaunchArgument('base_speed', default_value='0.3'),
        DeclareLaunchArgument('follow_enabled', default_value='true'),
        DeclareLaunchArgument('follow_enable_topic', default_value='/em_line_follow_enable'),
        Node(
            package='em_line_sensor',
            executable='em_line_follower_node',
            output='screen',
            parameters=[{
                'pair_topic': '/em_line_pair',
                'legacy_line_topic': '/em_line',
                'sensor_side': 'front',
                'cmd_vel_topic': '/cmd_vel',
                'follow_enable_topic': LaunchConfiguration('follow_enable_topic'),
                'follow_enabled': ParameterValue(
                    LaunchConfiguration('follow_enabled'),
                    value_type=bool),
                'publish_rate_hz': 30.0,
                'lost_timeout_ms': 300,
                'base_speed': ParameterValue(
                    LaunchConfiguration('base_speed'),
                    value_type=float),
                'min_speed_scale': 0.45,
                'kp': 0.008,
                'kd': 0.0,
                'max_angular_z': 0.5,
                'error_full_scale': 100,
                'search_when_lost': ParameterValue(
                    LaunchConfiguration('search_when_lost'),
                    value_type=bool),
                'lost_search_angular_z': ParameterValue(
                    LaunchConfiguration('lost_search_angular_z'),
                    value_type=float),
            }],
        )
    ])
