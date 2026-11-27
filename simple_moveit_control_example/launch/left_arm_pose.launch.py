"""Run the left-arm pose example against an already running control stack."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    def setup(context):
        sim = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
        hardware = Path(get_package_share_directory("diana_hardware"))
        control = Path(get_package_share_directory("dexman_control"))
        example = get_package_share_directory("simple_moveit_control_example")
        config = (
            MoveItConfigsBuilder("dexman", package_name="dexman_moveit_ros2ctrl")
            .robot_description(
                file_path=str(hardware / "urdf/dexman.ros2_control.urdf.xacro"),
                mappings={
                    "hardware_backend": "gazebo" if sim else "real",
                    "simulation_z_offset": LaunchConfiguration(
                        "simulation_z_offset"
                    ).perform(context),
                    "left_hand": "dh13",
                    "right_hand": "dh13",
                    "controllers_file": str(control / "config/controllers.yaml"),
                    "initial_positions_file": (
                        str(control / "config/initial_positions.yaml") if sim else ""
                    ),
                },
            )
            .trajectory_execution(file_path="config/moveit_controllers.yaml")
            .moveit_cpp(file_path=os.path.join(example, "config", "moveit_py.yaml"))
            .to_moveit_configs()
        )
        return [
            Node(
                package="simple_moveit_control_example",
                executable="left_arm_pose",
                name="simple_moveit_control_example",
                output="screen",
                parameters=[config.to_dict(), {"use_sim_time": sim}],
            )
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("simulation_z_offset", default_value="0.77"),
            OpaqueFunction(function=setup),
        ]
    )
