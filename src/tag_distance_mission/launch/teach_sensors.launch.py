"""Sensor-only setup for the interactive teacher; no motion controller."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tag_distance_mission.references import load_calibration
from tag_distance_mission.route import load_route


def generate_launch_description():
    share = Path(get_package_share_directory('tag_distance_mission'))
    return LaunchDescription([
        DeclareLaunchArgument('references_file', default_value=str(
            Path.home()/'wheeltec_ros2/calibration/tag_distance_mission/stations_reflector_16_to_0.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(share/'config/mission.yaml')),
        DeclareLaunchArgument('start_base', default_value='true'),
        DeclareLaunchArgument('start_camera', default_value='true'),
        DeclareLaunchArgument('start_line', default_value='true'),
        DeclareLaunchArgument('start_detector', default_value='true'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('line_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('image_topic', default_value='/image_raw'),
        OpaqueFunction(function=sensor_nodes),
    ])


def sensor_nodes(context):
    refs = LaunchConfiguration('references_file').perform(context)
    calibration = load_calibration(refs)
    route = list(load_route(LaunchConfiguration('params_file').perform(context)))
    base_share = Path(get_package_share_directory('turn_on_wheeltec_robot'))
    camera_share = Path(get_package_share_directory('usb_cam'))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(base_share/'launch/base_serial.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_base'))),
        Node(package='usb_cam', executable='usb_cam_node_exe', output='screen',
             condition=IfCondition(LaunchConfiguration('start_camera')),
             parameters=[str(camera_share/'config/params.yaml'), {
                 'video_device': LaunchConfiguration('video_device'),
                 'image_width': int(calibration['image_width']),
                 'image_height': int(calibration['image_height']),
                 'frame_id': calibration['camera_frame']}],
             remappings=[('image_raw', LaunchConfiguration('image_topic'))]),
        Node(package='em_line_sensor', executable='em_line_sensor_node', output='screen',
             respawn=True, respawn_delay=2.0,
             condition=IfCondition(LaunchConfiguration('start_line')), parameters=[{
                 'port_name': LaunchConfiguration('line_port'), 'baud_rate': 115200,
                 'topic_name': '/em_line', 'poll_ms': 10,
                 'data_timeout_sec': 3.0, 'require_pair': True}]),
        Node(package='tag_distance_mission', executable='distance_tag_detector',
             name='distance_tag_detector', output='screen',
             condition=IfCondition(LaunchConfiguration('start_detector')), parameters=[{
                 'references_file': refs, 'route': route,
                 'image_topic': LaunchConfiguration('image_topic')}]),
    ]
