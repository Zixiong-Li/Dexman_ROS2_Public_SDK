from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from dexman_calibrate.launch_helpers import (
    easy_handeye_evaluate,
    easy_handeye_publish,
    marker_nodes,
)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "name",
            default_value="right_arm_handeye",
            description="Saved easy_handeye2 calibration name to evaluate",
        ),
        # The camera driver and robot state publisher are expected to be
        # running already.  This launch supplies marker TF, the saved hand-eye
        # bridge, and the easy_handeye2 evaluator, but no hardware drivers.
        *marker_nodes(),
        # easy_handeye2's evaluator needs one connected TF tree.  The saved
        # eye_on_base result bridges <arm_base> -> camera_top_link.
        easy_handeye_publish(name=LaunchConfiguration("name")),
        easy_handeye_evaluate(name=LaunchConfiguration("name")),
    ])
