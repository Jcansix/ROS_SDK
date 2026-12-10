from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('grid_line_mission')
    default_params = package_share + '/config/two_point_cycle_mission.yaml'

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('tag_a_id', default_value='0'),
        DeclareLaunchArgument('tag_b_id', default_value='1'),
        DeclareLaunchArgument('turn_speed_rad_s', default_value='0.18'),
        DeclareLaunchArgument('turn_timeout_sec', default_value='25.0'),
        Node(
            package='grid_line_mission',
            executable='two_point_cycle_mission',
            name='two_point_cycle_mission',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'tag_a_id': ParameterValue(
                        LaunchConfiguration('tag_a_id'), value_type=int),
                    'tag_b_id': ParameterValue(
                        LaunchConfiguration('tag_b_id'), value_type=int),
                    'turn_speed_rad_s': ParameterValue(
                        LaunchConfiguration('turn_speed_rad_s'), value_type=float),
                    'turn_timeout_sec': ParameterValue(
                        LaunchConfiguration('turn_timeout_sec'), value_type=float),
                },
            ]),
    ])
