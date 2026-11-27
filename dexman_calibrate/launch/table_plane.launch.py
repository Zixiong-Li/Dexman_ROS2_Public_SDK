from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dexman_calibrate.launch_helpers import marker_nodes
from dexman_calibrate.marker_config import load_marker_config


def generate_launch_description():
    config = load_marker_config()
    return LaunchDescription([
        DeclareLaunchArgument(
            "tracking_base_frame", default_value=config["tracking_base_frame"]
        ),
        DeclareLaunchArgument(
            "tracking_marker_frame", default_value=config["tracking_marker_frame"]
        ),
        DeclareLaunchArgument("output", default_value="~/.ros2/dexman_calibrate/table_plane.yaml"),
        DeclareLaunchArgument("sample_count", default_value="100"),
        DeclareLaunchArgument("sample_period_s", default_value="0.05"),
        DeclareLaunchArgument(
            "marker_to_table_offset_m", default_value="[0.0, 0.0, 0.0]",
            description="Vector from marker origin to table plane, expressed in marker coordinates",
        ),
        # The camera driver is intentionally not started here. Marker
        # detection uses the shared AprilTag configuration.
        *marker_nodes(),
        Node(
            package="dexman_calibrate",
            executable="capture_table_plane",
            name="dexman_table_plane_calibrator",
            output="screen",
            parameters=[{
                "tracking_base_frame": LaunchConfiguration("tracking_base_frame"),
                "tracking_marker_frame": LaunchConfiguration("tracking_marker_frame"),
                "output": LaunchConfiguration("output"),
                "sample_count": LaunchConfiguration("sample_count"),
                "sample_period_s": LaunchConfiguration("sample_period_s"),
                "marker_to_table_offset_m": LaunchConfiguration("marker_to_table_offset_m"),
            }],
        ),
    ])
