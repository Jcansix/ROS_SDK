from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = get_package_share_directory('grid_line_mission')
    default_params += '/config/apriltag_detector.yaml'

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('image_topic', default_value='/image_raw'),
        DeclareLaunchArgument('camera_info_file', default_value=''),
        DeclareLaunchArgument('diagnostic_mode', default_value='false'),
        Node(
            package='grid_line_mission',
            executable='apriltag_detector',
            name='apriltag_detector',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'image_topic': LaunchConfiguration('image_topic'),
                    'camera_info_file': LaunchConfiguration('camera_info_file'),
                    'diagnostic_mode': ParameterValue(
                        LaunchConfiguration('diagnostic_mode'), value_type=bool),
                },
            ]),
    ])
