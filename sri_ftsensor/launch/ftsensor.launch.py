from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("name", default_value="sri_ftsensor_left"),
            DeclareLaunchArgument("port", default_value="/dev/left_sri"),
            DeclareLaunchArgument("frame_id", default_value="left_sensor_link"),
            # Unique name: a shared LaunchConfiguration "baudrate" would collide with qrby_hand (115200).
            DeclareLaunchArgument("ft_baudrate", default_value="230400"),
            Node(
                package="sri_ftsensor",
                executable="ft_node",
                name=LaunchConfiguration("name"),
                output="screen",
                parameters=[
                    {
                        "port": LaunchConfiguration("port"),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "baudrate": ParameterValue(
                            LaunchConfiguration("ft_baudrate"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
