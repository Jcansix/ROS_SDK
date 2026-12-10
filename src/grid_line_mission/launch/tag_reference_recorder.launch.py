from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tag_id', default_value='0'),
        DeclareLaunchArgument('sample_count', default_value='30'),
        DeclareLaunchArgument('output_file', default_value='/tmp/tag_reference.yaml'),
        Node(
            package='grid_line_mission',
            executable='tag_reference_recorder',
            name='tag_reference_recorder',
            output='screen',
            parameters=[{
                'tag_id': ParameterValue(
                    LaunchConfiguration('tag_id'), value_type=int),
                'sample_count': ParameterValue(
                    LaunchConfiguration('sample_count'), value_type=int),
                'output_file': LaunchConfiguration('output_file'),
            }]),
    ])
