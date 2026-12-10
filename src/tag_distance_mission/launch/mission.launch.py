from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from tag_distance_mission.route import load_route


def generate_launch_description():
    share = Path(get_package_share_directory('tag_distance_mission'))
    return LaunchDescription([
        DeclareLaunchArgument('references_file', description='Absolute path to calibrated/taught station YAML'),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/mission.yaml')),
        DeclareLaunchArgument('image_topic', default_value='/image_raw'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('external_capture', default_value='false'),
        DeclareLaunchArgument('capture_start_tag', default_value='16'),
        OpaqueFunction(function=mission_nodes),
    ])


def mission_nodes(context):
    share = Path(get_package_share_directory('tag_distance_mission'))
    refs = LaunchConfiguration('references_file')
    params_file = LaunchConfiguration('params_file').perform(context)
    route = list(load_route(params_file))
    return [
        Node(package='tag_distance_mission', executable='distance_tag_detector',
             name='distance_tag_detector', output='screen', parameters=[{
                 'references_file': refs, 'image_topic': LaunchConfiguration('image_topic'),
                 'route': route}]),
        Node(package='em_line_sensor', executable='em_line_follower_node',
             name='distance_front_line_follower', output='screen', parameters=[{
                 'pair_topic': '/em_line_pair', 'legacy_line_topic': '', 'sensor_side': 'front',
                 'cmd_vel_topic': '/distance/follow_cmd_front',
                 'follow_enable_topic': '/distance/follow_enable', 'follow_enabled': True,
                 'base_speed': .2, 'kp': .008, 'kd': 0., 'max_angular_z': .5,
                 'search_when_lost': False, 'lost_timeout_ms': 300}]),
        Node(package='em_line_sensor', executable='em_line_follower_node',
             name='distance_rear_line_follower', output='screen', parameters=[
                 str(share / 'config/rear_line_calibration.yaml'), {
                 'pair_topic': '/em_line_pair', 'legacy_line_topic': '', 'sensor_side': 'rear',
                 'cmd_vel_topic': '/distance/follow_cmd_rear',
                 'follow_enable_topic': '/distance/follow_enable', 'follow_enabled': True,
                 'base_speed': .2, 'kp': .003, 'kd': 0., 'max_angular_z': .15,
                 'search_when_lost': False, 'lost_timeout_ms': 300}]),
        Node(package='tag_distance_mission', executable='distance_mission',
             name='tag_distance_mission', output='screen', parameters=[
                 params_file, {'references_file': refs,
                               'external_capture': ParameterValue(LaunchConfiguration('external_capture'), value_type=bool),
                               'capture_start_tag': ParameterValue(LaunchConfiguration('capture_start_tag'), value_type=int),
                                                     'odom_topic': LaunchConfiguration('odom_topic')}]),
    ]
