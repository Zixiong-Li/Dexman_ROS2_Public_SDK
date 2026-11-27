"""Launch helpers shared by the Dexman calibration entry points."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from dexman_calibrate.marker_config import (
    apriltag_parameters,
    load_marker_config,
    resolve_marker_topics,
)


def marker_nodes():
    """Start AprilTag detection. The camera driver is expected to be running.

    ``apriltag_ros`` only accepts a rectified image. When the configured topic
    is ``image_raw``, ``image_proc`` rectifies it first and the detector
    subscribes to that rectified sibling. Both topics stay next to
    ``camera_info``, which is how ``apriltag_ros`` finds the intrinsics in ``P``.
    """
    config = load_marker_config()
    topics = resolve_marker_topics(config)
    nodes = []
    if topics.source_image is not None:
        nodes.append(Node(
            package="image_proc",
            executable="rectify_node",
            name="top_camera_rectify",
            output="screen",
            remappings=[
                ("image", topics.source_image),
                ("image_rect", topics.apriltag_image),
            ],
        ))
    nodes.append(Node(
        package="apriltag_ros",
        executable="apriltag_node",
        name="apriltag",
        output="screen",
        parameters=[apriltag_parameters(config)],
        remappings=[
            ("image_rect", topics.apriltag_image),
        ],
    ))
    return nodes


def easy_handeye_calibrate(*, name, robot_base_frame, robot_effector_frame):
    config = load_marker_config()
    launch_path = os.path.join(
        get_package_share_directory("easy_handeye2"), "launch", "calibrate.launch.py"
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments={
            "calibration_type": "eye_on_base",
            "name": name,
            "robot_base_frame": robot_base_frame,
            "robot_effector_frame": robot_effector_frame,
            "tracking_base_frame": config["tracking_base_frame"],
            "tracking_marker_frame": config["tracking_marker_frame"],
        }.items(),
    )


def easy_handeye_evaluate(name):
    """Open easy_handeye2's evaluator for a saved calibration.

    The evaluator loads the calibration metadata from ``name`` and resolves
    the robot/tracking frames stored in that file.  The caller is responsible
    for providing the robot TF and camera/AprilTag TF; this helper intentionally
    does not start either hardware stack.
    """
    launch_path = os.path.join(
        get_package_share_directory("easy_handeye2"), "launch", "evaluate.launch.py"
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments={"name": name}.items(),
    )


def easy_handeye_publish(name, *, condition=None):
    launch_path = os.path.join(
        get_package_share_directory("easy_handeye2"), "launch", "publish.launch.py"
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments={"name": name}.items(),
        condition=condition,
    )
