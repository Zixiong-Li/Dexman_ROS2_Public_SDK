import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    this_launch = os.path.join(
        get_package_share_directory("sri_ftsensor"), "launch", "ftsensor.launch.py"
    )
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(this_launch),
                launch_arguments={
                    "name": "sri_ftsensor_left",
                    "port": "/dev/left_sri",
                    "frame_id": "left_sensor_link",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(this_launch),
                launch_arguments={
                    "name": "sri_ftsensor_right",
                    "port": "/dev/right_sri",
                    "frame_id": "right_sensor_link",
                }.items(),
            ),
        ]
    )
