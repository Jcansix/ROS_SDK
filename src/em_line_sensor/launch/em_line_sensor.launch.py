from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import launch_ros.actions
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port_name = LaunchConfiguration("port_name", default="/dev/em_line_sensor")
    baud_rate = LaunchConfiguration("baud_rate", default="115200")
    topic_name = LaunchConfiguration("topic_name", default="/em_line")
    pair_topic_name = LaunchConfiguration("pair_topic_name", default="/em_line_pair")
    poll_ms = LaunchConfiguration("poll_ms", default="10")

    return LaunchDescription([
        DeclareLaunchArgument("port_name", default_value="/dev/em_line_sensor"),
        DeclareLaunchArgument("baud_rate", default_value="115200"),
        DeclareLaunchArgument("topic_name", default_value="/em_line"),
        DeclareLaunchArgument("pair_topic_name", default_value="/em_line_pair"),
        DeclareLaunchArgument("poll_ms", default_value="10"),
        DeclareLaunchArgument("data_timeout_sec", default_value="3.0"),
        DeclareLaunchArgument("require_pair", default_value="false"),
        launch_ros.actions.Node(
            package="em_line_sensor",
            executable="em_line_sensor_node",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                "port_name": port_name,
                "baud_rate": baud_rate,
                "topic_name": topic_name,
                "pair_topic_name": pair_topic_name,
                "poll_ms": poll_ms,
                "data_timeout_sec": ParameterValue(
                    LaunchConfiguration("data_timeout_sec"), value_type=float),
                "require_pair": ParameterValue(
                    LaunchConfiguration("require_pair"), value_type=bool),
            }],
        ),
    ])
