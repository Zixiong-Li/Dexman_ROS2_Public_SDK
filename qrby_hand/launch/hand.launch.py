from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("name", default_value="qrby_hand_right"),
            DeclareLaunchArgument("side", default_value="right"),
            DeclareLaunchArgument("port", default_value="/dev/right_hand"),
            DeclareLaunchArgument("prefix", default_value="right_"),
            DeclareLaunchArgument("hand_baudrate", default_value="115200"),
            DeclareLaunchArgument("rate", default_value="30.0"),
            DeclareLaunchArgument("read_angle_feedback", default_value="true"),
            DeclareLaunchArgument("angle_query_timeout_ms", default_value="30"),
            Node(
                package="qrby_hand",
                executable="hand_node",
                name=LaunchConfiguration("name"),
                output="screen",
                parameters=[
                    {
                        "side": LaunchConfiguration("side"),
                        "port": LaunchConfiguration("port"),
                        "prefix": LaunchConfiguration("prefix"),
                        "baudrate": ParameterValue(
                            LaunchConfiguration("hand_baudrate"), value_type=int
                        ),
                        "rate": ParameterValue(LaunchConfiguration("rate"), value_type=float),
                        "read_angle_feedback": ParameterValue(
                            LaunchConfiguration("read_angle_feedback"), value_type=bool),
                        "angle_query_timeout_ms": ParameterValue(
                            LaunchConfiguration("angle_query_timeout_ms"), value_type=int),
                    }
                ],
            ),
        ]
    )
