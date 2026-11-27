from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dexman_calibrate.launch_helpers import easy_handeye_calibrate, marker_nodes


def _setup(context, *args, **kwargs):
    reference_arm = LaunchConfiguration('reference_arm').perform(context).strip().lower()
    if reference_arm not in {'left', 'right'}:
        raise RuntimeError("reference_arm must be 'left' or 'right'")

    robot_base_frame = LaunchConfiguration('robot_base_frame').perform(context).strip()
    robot_effector_frame = LaunchConfiguration('robot_effector_frame').perform(context).strip()
    # Keep the convenient ``reference_arm:=right`` form while still allowing
    # explicit frame overrides for non-standard robot descriptions.  The
    # declared default is left_link7 because left is the documented default.
    if reference_arm == 'right' and robot_effector_frame == 'left_link7':
        robot_effector_frame = 'right_link7'

    name = LaunchConfiguration('name').perform(context).strip()
    return [
        *marker_nodes(),
        easy_handeye_calibrate(
            name=name,
            robot_base_frame=robot_base_frame,
            robot_effector_frame=robot_effector_frame,
        ),
        Node(
            package='dexman_calibrate',
            executable='publish_top_camera_calibration',
            name='top_camera_calibration_publisher',
            output='screen',
            parameters=[{'name': name}],
            condition=IfCondition(LaunchConfiguration('publish_result')),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'reference_arm', default_value='left',
            description='Trusted arm used for base_link -> camera_top_link calibration',
        ),
        DeclareLaunchArgument(
            'robot_base_frame', default_value='base_link',
            description='Robot base frame used by the top-camera calibration',
        ),
        DeclareLaunchArgument(
            'robot_effector_frame', default_value='left_link7',
            description='Robot effector; right_link7 is selected automatically for reference_arm:=right',
        ),
        DeclareLaunchArgument('name', default_value='top_camera_cal'),
        DeclareLaunchArgument(
            'publish_result', default_value='false',
            description='Also publish the saved calibration as base_link -> camera_top_link',
        ),
        OpaqueFunction(function=_setup),
    ])
