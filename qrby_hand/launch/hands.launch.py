import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    this_launch = os.path.join(get_package_share_directory("qrby_hand"), "launch", "hand.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(this_launch),
                launch_arguments={
                    "name": "qrby_hand_left",
                    "side": "left",
                    "port": "/dev/left_hand",
                    "prefix": "left_",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(this_launch),
                launch_arguments={
                    "name": "qrby_hand_right",
                    "side": "right",
                    "port": "/dev/right_hand",
                    "prefix": "right_",
                }.items(),
            ),
        ]
    )
