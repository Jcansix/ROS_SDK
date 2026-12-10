"""Single 0.5 m feasibility run; use an already running sensor/vision stack."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('tag_distance_mission'))
    return LaunchDescription([
        DeclareLaunchArgument('references_file', default_value=str(
            Path.home()/'wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml')),
        Node(package='em_line_sensor', executable='em_line_follower_node',
             name='distance_front_line_follower', output='screen', parameters=[{
                 'pair_topic': '/em_line_pair', 'legacy_line_topic': '', 'sensor_side': 'front',
                 'cmd_vel_topic': '/distance/follow_cmd_front',
                 'follow_enable_topic': '/distance/follow_enable', 'follow_enabled': True,
                 'base_speed': .2, 'kp': .008, 'kd': 0., 'max_angular_z': .5,
                 'search_when_lost': False, 'lost_timeout_ms': 300}]),
        Node(package='tag_distance_mission', executable='distance_mission',
             name='tag_distance_mission', output='screen', parameters=[
                 str(share/'config/mission.yaml'), {
                     'route': [16, 15], 'segment_m': .5,
                     'reference_mode': 'reflector_next_tag',
                     'references_file': LaunchConfiguration('references_file')}]),
    ])
