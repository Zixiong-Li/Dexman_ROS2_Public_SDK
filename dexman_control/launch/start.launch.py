import os
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Hand device aliases follow the physical side: left hand -> /dev/left_hand,
    # right hand -> /dev/right_hand.  Keep both mappings configurable because
    # CH340 devices have no stable serial number and are bound by USB path in udev.
    # Which hand is mounted is selected only by dexman.urdf.xacro.
    hand_left_port = DeclareLaunchArgument(
        "left_hand_port", default_value="/dev/left_hand",
        description="Serial device used by the qrby left hand")
    hand_right_port = DeclareLaunchArgument(
        "right_hand_port", default_value="/dev/right_hand",
        description="Serial device used by the qrby right hand")
    paxini_hand_left_port = DeclareLaunchArgument(
        "paxini_left_hand_port", default_value="/dev/paxini/LEFT",
        description="Serial device used by the paxini left hand")
    paxini_hand_right_port = DeclareLaunchArgument(
        "paxini_right_hand_port", default_value="/dev/paxini/RIGHT",
        description="Serial device used by the paxini right hand")
    ft_left_port = DeclareLaunchArgument(
        "left_ft_port", default_value="/dev/left_sri",
        description="Serial device used by the left six-axis FT sensor")
    ft_right_port = DeclareLaunchArgument(
        "right_ft_port", default_value="/dev/right_sri",
        description="Serial device used by the right six-axis FT sensor")
    publish_top_camera_cal = DeclareLaunchArgument(
        "publish_top_camera_cal", default_value="false",
        description="Publish a reviewed base_link -> camera_top_link calibration")
    top_camera_calibration_name = DeclareLaunchArgument(
        "top_camera_calibration_name", default_value="top_camera_cal",
        description="easy_handeye2 calibration name for the optional top-camera TF")

    # ================================================================
    # Diana Robot
    # ================================================================
    diana_left = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("diana_bringup"),
            "launch",
            "diana.launch.py",
        ),
        launch_arguments={
            "robot_id": "left",
            "robot_ip": "192.168.20.2",
            "joint_names":
                "[left_joint1, left_joint2, left_joint3, left_joint4, left_joint5, left_joint6, left_joint7]",
            # Flip to true to run the 1 kHz gravity-compensation loop on the left arm.
            "enable_addmitance_controller": "false",
        }.items(),
    )

    diana_right = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("diana_bringup"),
            "launch",
            "diana.launch.py",
        ),
        launch_arguments={
            "robot_id": "right",
            "robot_ip": "192.168.20.3",
            "joint_names":
                "[right_joint1, right_joint2, right_joint3, right_joint4, right_joint5, right_joint6, right_joint7]",
        }.items(),
    )

    # ================================================================
    # Robot model, joint states, and the hand selected by the xacro
    # ================================================================
    def launch_model(context, *_args, **_kwargs):
        dexman_package = get_package_share_directory("dexman_description")
        urdf_path = os.path.join(dexman_package, "robots", "dexman", "dexman.urdf.xacro")
        robot_description = xacro.process_file(urdf_path).toxml()
        link_names = {
            link.get("name")
            for link in ET.fromstring(robot_description).findall("link")
        }

        def mounted_hand(side):
            has_dh13 = f"{side}_palm_link" in link_names
            has_qrby = f"{side}_hand_base" in link_names
            if has_dh13 and has_qrby:
                raise RuntimeError(f"{side} model contains both a DexH13 palm and a QRBY hand")
            if has_dh13:
                return "dh13"
            if has_qrby:
                return "qrby"
            return "none"

        actions = [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{
                    "robot_description": robot_description,
                    "frame_prefix": "",
                    "ignore_timestamp": False,
                }],
            )
        ]
        sources = [
            "/diana7_left/joint_states",
            "/diana7_right/joint_states",
        ]
        for side in ("left", "right"):
            choice = mounted_hand(side)
            if choice == "dh13":
                port = LaunchConfiguration(f"paxini_{side}_hand_port").perform(context)
                sources.append(f"/dexh13_{side}/joint_states")
                actions.append(
                    Node(
                        package="dexh13_hand",
                        executable="hand_node",
                        name=f"dexh13_{side}",
                        output="screen",
                        parameters=[{
                            "side": side,
                            "hand_port": port,
                            "prefix": f"{side}_",
                            "frame_id": f"{side}_palm_link",
                            "connect_on_start": True,
                            "init_on_start": True,
                        }],
                    )
                )
            elif choice == "qrby":
                port = LaunchConfiguration(f"{side}_hand_port").perform(context)
                sources.append(f"/qrby_hand_{side}/joint_states")
                actions.append(
                    Node(
                        package="qrby_hand",
                        executable="hand_node",
                        name=f"qrby_hand_{side}",
                        output="screen",
                        parameters=[{
                            "side": side,
                            "port": port,
                            "prefix": f"{side}_",
                            "rate": 30.0,
                        }],
                    )
                )
        actions.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                name="joint_state_publisher",
                output="screen",
                parameters=[{
                    "source_list": sources,
                    "rate": 100,
                }],
            )
        )
        return actions

    # ================================================================
    # 六维力
    # ================================================================
    ft_launch = os.path.join(
        get_package_share_directory("sri_ftsensor"), "launch", "ftsensor.launch.py")
    ft_left = IncludeLaunchDescription(
        ft_launch,
        launch_arguments={
            "name": "sri_ftsensor_left",
            "port": LaunchConfiguration("left_ft_port"),
            "frame_id": "left_sensor_link",
        }.items(),
    )
    ft_right = IncludeLaunchDescription(
        ft_launch,
        launch_arguments={
            "name": "sri_ftsensor_right",
            "port": LaunchConfiguration("right_ft_port"),
            "frame_id": "right_sensor_link",
        }.items(),
    )

    # ================================================================
    # RealSense 相机
    # ================================================================
    realsense_camera_top = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("realsense2_camera"),
            "launch",
            "rs_launch.py",
        ),
        launch_arguments={
            # --- SN 绑定 ---
            # "serial_no": "'412622270884'",
            # --- 相机命名与命名空间 ---
            "camera_name": "camera_top",
            "camera_namespace": "camera",
            # --- 启用深度与彩色流 ---
            "enable_depth": "true",
            "enable_color": "true",
            "enable_infra": "false",
            "enable_infra1": "false",
            # --- 点云 ---
            # 关闭 realsense 自带点云，改用下方 depth_image_proc 生成
            # (realsense 的 /depth/color/points 在 depth 坐标系，与 SAM mask 错位)
            "pointcloud.enable": "false",
            "pointcloud.ordered_pc": "true",
            "pointcloud.allow_no_texture_points": "false",
            "decimation_filter.enable":"true",
            "spatial_filter.enable":"true",
            "temporal_filter.enable":"true",
            "hole_filling_filter.enable":"true",
            # --- 深度对齐到彩色 (生成对齐的深度图 & 彩色点云) ---
            "align_depth.enable": "true",
            # --- 深度着色 (将深度图转为彩色便于可视化) ---
            "colorizer.enable": "false",
            # --- 彩色流分辨率 ---
            "rgb_camera.color_profile": "1280x720x15",
            "depth_module.depth_profile": "1280x720x15",
            "depth_module.color_profile": "1280x720x15",
            "depth_module.infra_profile": "1280x720x15",
            # --- TF ---
            "publish_tf": "true",
            "tf_publish_rate": "0.0",
            # --- 输出 ---
            "output": "screen",
            "log_level": "info",
        }.items(),
    )

    ld = []

    # ================================================================
    # Optional reviewed top-camera calibration
    # ================================================================
    # Deliberately disabled by default: the presence of a .calib file must
    # never silently change the robot TF tree after the camera is moved.
    top_camera_publish = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("easy_handeye2"),
            "launch",
            "publish.launch.py",
        ),
        launch_arguments={
            "name": LaunchConfiguration("top_camera_calibration_name"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("publish_top_camera_cal")),
    )
    ld.append(top_camera_publish)

    # ================================================================
    # LaunchDescription
    # ================================================================

    ld.extend([
            diana_left,
            diana_right,
            OpaqueFunction(function=launch_model),
            ft_left,
            ft_right,
            realsense_camera_top,
        ])

    return LaunchDescription(
        [hand_left_port, hand_right_port,paxini_hand_left_port,paxini_hand_right_port,
         ft_left_port, ft_right_port,
         publish_top_camera_cal, top_camera_calibration_name] + ld
    )
