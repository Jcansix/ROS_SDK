from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('grid_line_mission')
    default_params = package_share + '/config/single_edge_mission.yaml'

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('start_tag_id', default_value='0'),
        DeclareLaunchArgument('goal_tag_id', default_value='1'),
        Node(
            package='grid_line_mission',
            executable='single_edge_mission',
            name='single_edge_mission',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'start_tag_id': ParameterValue(
                        LaunchConfiguration('start_tag_id'), value_type=int),
                    'goal_tag_id': ParameterValue(
                        LaunchConfiguration('goal_tag_id'), value_type=int),
                },
            ]),
    ])
