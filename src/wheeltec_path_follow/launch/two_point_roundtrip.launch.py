import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    wheeltec_path_follow_dir = get_package_share_directory('wheeltec_path_follow')

    wheeltec_robot_dir = get_package_share_directory('turn_on_wheeltec_robot')
    wheeltec_robot_launch_dir = os.path.join(wheeltec_robot_dir, 'launch')

    wheeltec_nav_dir = get_package_share_directory('wheeltec_nav2')
    wheeltec_nav_launch_dir = os.path.join(wheeltec_nav_dir, 'launch')
    default_map_file = os.path.join(wheeltec_nav_dir, 'map', 'WHEELTEC.yaml')
    default_params_file = os.path.join(
        wheeltec_path_follow_dir, 'launch', 'param_senior_4wd_bs.yaml')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params')

    em_line_dir = get_package_share_directory('em_line_sensor')
    em_line_launch_dir = os.path.join(em_line_dir, 'launch')

    line_enable_topic = LaunchConfiguration('line_enable_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map_file,
            description='Full path to the map yaml file'),
        DeclareLaunchArgument(
            'params',
            default_value=default_params_file,
            description='Full path to the Nav2 parameter file'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('pose_a_x', default_value='0.0'),
        DeclareLaunchArgument('pose_a_y', default_value='0.0'),
        DeclareLaunchArgument('pose_a_yaw', default_value='0.0'),
        DeclareLaunchArgument('pose_b_x', default_value='1.0'),
        DeclareLaunchArgument('pose_b_y', default_value='0.0'),
        DeclareLaunchArgument('pose_b_yaw', default_value='3.1415926'),
        DeclareLaunchArgument(
            'line_distance_m',
            default_value='-1.0',
            description='Distance for each electromagnetic straight segment. '
                        'Use -1 to infer from A/B positions.'),
        DeclareLaunchArgument(
            'cycle_count',
            default_value='0',
            description='0 means loop forever'),
        DeclareLaunchArgument('nav_timeout_sec', default_value='180.0'),
        DeclareLaunchArgument('line_timeout_sec', default_value='60.0'),
        DeclareLaunchArgument('line_enable_topic', default_value='/em_line_follow_enable'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(wheeltec_robot_launch_dir, 'turn_on_wheeltec_robot.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(wheeltec_robot_launch_dir, 'wheeltec_lidar.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(wheeltec_nav_launch_dir, 'bringup_launch.py')),
            launch_arguments={
                'map': map_file,
                'use_sim_time': use_sim_time,
                'params_file': params_file}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(em_line_launch_dir, 'em_line_sensor.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(em_line_launch_dir, 'em_line_follower.launch.py')),
            launch_arguments={
                'follow_enabled': 'false',
                'follow_enable_topic': line_enable_topic}.items(),
        ),
        Node(
            package='wheeltec_path_follow',
            executable='two_point_roundtrip.py',
            name='two_point_roundtrip',
            output='screen',
            parameters=[{
                'pose_a_x': ParameterValue(LaunchConfiguration('pose_a_x'), value_type=float),
                'pose_a_y': ParameterValue(LaunchConfiguration('pose_a_y'), value_type=float),
                'pose_a_yaw': ParameterValue(LaunchConfiguration('pose_a_yaw'), value_type=float),
                'pose_b_x': ParameterValue(LaunchConfiguration('pose_b_x'), value_type=float),
                'pose_b_y': ParameterValue(LaunchConfiguration('pose_b_y'), value_type=float),
                'pose_b_yaw': ParameterValue(LaunchConfiguration('pose_b_yaw'), value_type=float),
                'line_distance_m': ParameterValue(
                    LaunchConfiguration('line_distance_m'),
                    value_type=float),
                'cycle_count': ParameterValue(
                    LaunchConfiguration('cycle_count'),
                    value_type=int),
                'nav_timeout_sec': ParameterValue(
                    LaunchConfiguration('nav_timeout_sec'),
                    value_type=float),
                'line_timeout_sec': ParameterValue(
                    LaunchConfiguration('line_timeout_sec'),
                    value_type=float),
                'line_enable_topic': line_enable_topic,
                'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
                'odom_topic': LaunchConfiguration('odom_topic'),
            }],
        ),
    ])
