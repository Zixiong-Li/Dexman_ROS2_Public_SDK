from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from dexman_calibrate.launch_helpers import easy_handeye_calibrate, marker_nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("name", default_value="right_arm_handeye"),
        *marker_nodes(),
        easy_handeye_calibrate(
            name=LaunchConfiguration("name"),
            robot_base_frame="right_base_link",
            robot_effector_frame="right_link7",
        ),
    ])
