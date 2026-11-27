import os
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Fallback when active_installation_params.xacro cannot be read.
# Same numbers as dexman_description/config/default_installation_params.xacro.
_LEFT_INSTALL_RPY = [-1.04919817121, -0.698280688524, -0.372433749971]
_LEFT_INSTALL_XYZ = [0.0, 0.10226963534, 0.421108247415]
_RIGHT_INSTALL_RPY = [1.05214067504, -0.692711003581, 0.362864230278]
_RIGHT_INSTALL_XYZ = [0.0, -0.10226963534, 0.423400099967]
_XACRO_NS = {"xacro": "http://www.ros.org/wiki/xacro"}
_INSTALL_FIELDS = ("x", "y", "z", "roll", "pitch", "yaw")


def _parse_joint_names(raw: str):
    text = (raw or "").strip()
    if not text:
        return ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]
    try:
        parsed = yaml.safe_load(text)
        if isinstance(parsed, list):
            return [str(item) for item in parsed]
    except yaml.YAMLError:
        pass
    return [item.strip() for item in text.split(",") if item.strip()]


def _as_bool(raw: str) -> bool:
    return (raw or "").strip().lower() in ("true", "1", "yes")


def _parse_doubles(raw: str, fallback):
    try:
        parsed = yaml.safe_load(raw or "")
        if isinstance(parsed, list) and parsed:
            return [float(item) for item in parsed]
    except (yaml.YAMLError, TypeError, ValueError):
        pass
    return list(fallback)


def _parse_active_install(path: str, side: str):
    root = ET.parse(path).getroot()
    found = {}
    prefix = f"dexman_active_{side}_base_"
    for prop in root.findall("xacro:property", _XACRO_NS):
        name = prop.get("name") or ""
        if not name.startswith(prefix):
            continue
        field = name[len(prefix):]
        if field not in _INSTALL_FIELDS:
            continue
        found[field] = float(prop.get("value"))
    if any(field not in found for field in _INSTALL_FIELDS):
        return None
    xyz = [found["x"], found["y"], found["z"]]
    rpy = [found["roll"], found["pitch"], found["yaw"]]
    return xyz, rpy


def _active_install_path():
    return os.path.join(
        get_package_share_directory("dexman_description"),
        "config",
        "active_installation_params.xacro",
    )


def _install_pose(side: str):
    fallback_xyz = list(_RIGHT_INSTALL_XYZ if side == "right" else _LEFT_INSTALL_XYZ)
    fallback_rpy = list(_RIGHT_INSTALL_RPY if side == "right" else _LEFT_INSTALL_RPY)
    try:
        path = _active_install_path()
        parsed = _parse_active_install(path, side)
    except (PackageNotFoundError, ET.ParseError, OSError, ValueError) as exc:
        print(f"diana.launch: cannot read active installation params ({exc}); using {side} defaults")
        return fallback_xyz, fallback_rpy
    if parsed is None:
        print(f"diana.launch: active installation params missing {side} pose; using defaults")
        return fallback_xyz, fallback_rpy
    print(f"diana.launch: {side} install rpy from {path}: {parsed[1]}")
    return parsed


def _launch_setup(context, *args, **kwargs):
    robot_id = LaunchConfiguration("robot_id").perform(context).strip()

    node_name = f"diana7_{robot_id}" if robot_id else "diana7"
    joint_names = _parse_joint_names(LaunchConfiguration("joint_names").perform(context))
    if robot_id:
        prefix = f"{robot_id}_"
        joint_names = [
            name if name.startswith(prefix) else prefix + name for name in joint_names
        ]
    connect_on_start = _as_bool(LaunchConfiguration("connect_on_start").perform(context))
    enable_admittance = _as_bool(LaunchConfiguration("enable_addmitance_controller").perform(context))
    enable_cartesian = _as_bool(LaunchConfiguration("enable_cartesian_impedance").perform(context))
    push_period_ms = int(LaunchConfiguration("push_period_ms").perform(context))
    if enable_admittance and enable_cartesian:
        raise RuntimeError(
            "enable_addmitance_controller and enable_cartesian_impedance cannot both be true"
        )

    install_xyz, install_rpy = _install_pose("right" if robot_id == "right" else "left")

    urdf_xml = ""
    if enable_admittance or enable_cartesian:
        prefix = f"{robot_id}_" if robot_id else ""
        urdf_path = os.path.join(
            get_package_share_directory("diana_description"),
            "robots",
            "diana7",
            "diana7.urdf.xacro",
        )
        urdf_xml = xacro.process_file(
            urdf_path,
            mappings={"prefix": prefix, "use_gazebo": "false"},
        ).toxml()
        if push_period_ms != 1:
            push_period_ms = 1

    node = Node(
        package="diana_bringup",
        executable="diana_node",
        name=node_name,
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "robot_id": robot_id,
                "robot_ip": LaunchConfiguration("robot_ip").perform(context),
                "connect_on_start": connect_on_start,
                "push_period_ms": push_period_ms,
                "joint_names": joint_names,
                "servo.time": float(LaunchConfiguration("servo_time").perform(context)),
                "servo.lookahead_time": float(LaunchConfiguration("servo_lookahead_time").perform(context)),
                "servo.gain": float(LaunchConfiguration("servo_gain").perform(context)),
                "servo.scale": float(LaunchConfiguration("servo_scale").perform(context)),
                "servo.min_interval": float(LaunchConfiguration("servo_min_interval").perform(context)),
                "goal_tolerance": float(LaunchConfiguration("goal_tolerance").perform(context)),
                "identification.output_root": LaunchConfiguration(
                    "identification_output_root"
                ).perform(context),
                "identification.max_samples": int(
                    LaunchConfiguration("identification_max_samples").perform(context)
                ),
                "identification.endpoint_velocity_tolerance": float(
                    LaunchConfiguration(
                        "identification_endpoint_velocity_tolerance"
                    ).perform(context)
                ),
                "admittance.enable": enable_admittance,
                "admittance.urdf_xml": urdf_xml,
                "admittance.install_rpy": install_rpy,
                "admittance.install_xyz": install_xyz,
                "admittance.torque_scale": float(LaunchConfiguration("admittance_torque_scale").perform(context)),
                "admittance.damping": _parse_doubles(
                    LaunchConfiguration("admittance_damping").perform(context),
                    [2.0, 2.0, 1.0, 1.0, 0.5, 0.5, 0.5],
                ),
                "admittance.cycle_hz": int(LaunchConfiguration("admittance_cycle_hz").perform(context)),
                "admittance.send_duration": float(LaunchConfiguration("admittance_send_duration").perform(context)),
                "admittance.velocity_limit": float(LaunchConfiguration("admittance_velocity_limit").perform(context)),
                "cartesian_impedance.enable": enable_cartesian,
                "cartesian_impedance.urdf_xml": urdf_xml if enable_cartesian else "",
                "cartesian_impedance.stiffness": _parse_doubles(
                    LaunchConfiguration("cartesian_stiffness").perform(context),
                    [800.0, 800.0, 800.0, 40.0, 40.0, 40.0],
                ),
                "cartesian_impedance.damping": _parse_doubles(
                    LaunchConfiguration("cartesian_damping").perform(context),
                    [80.0, 80.0, 80.0, 2.5, 2.5, 2.5],
                ),
            }
        ],
    )
    return [node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_id",
                default_value="",
                description="节点名后缀，如 left / right；非空时节点为 diana7_{id}，关节名与 URDF 自动加 {id}_ 前缀",
            ),
            DeclareLaunchArgument(
                "robot_ip",
                default_value="192.168.20.2",
                description="控制器 IP；左臂默认 192.168.20.2，右臂请传入 192.168.20.3",
            ),
            DeclareLaunchArgument(
                "connect_on_start",
                default_value="true",
                description="true 时启动即 initSrv 连接控制器；false 只拉起 ROS 接口",
            ),
            DeclareLaunchArgument(
                "push_period_ms",
                default_value="10",
                description="setPushPeriod 周期（ms），必须 ≤10（≥100 Hz）。导纳、笛卡尔阻抗或动力学模型开启时会被改成 1",
            ),
            DeclareLaunchArgument(
                "joint_names",
                default_value="[joint1, joint2, joint3, joint4, joint5, joint6, joint7]",
                description="7 个关节名，YAML 列表或逗号分隔。robot_id 非空且未带前缀时自动加 {id}_",
            ),
            DeclareLaunchArgument(
                "servo_time",
                default_value="0.01",
                description="servoJ/servoL 默认运动时间（s），对应参数 servo.time",
            ),
            DeclareLaunchArgument(
                "servo_lookahead_time",
                default_value="0.1",
                description="默认前瞻时间（s），手册约 0.03–0.2，对应 servo.lookahead_time",
            ),
            DeclareLaunchArgument(
                "servo_gain",
                default_value="300.0",
                description="默认伺服增益，手册约 100–2000，对应 servo.gain",
            ),
            DeclareLaunchArgument(
                "servo_scale",
                default_value="1.0",
                description="servoL 默认平滑比例，对应 servo.scale；话题里 scale<0 时用此值",
            ),
            DeclareLaunchArgument(
                "servo_min_interval",
                default_value="0.005",
                description="伺服话题最短间隔（s），对应 servo.min_interval",
            ),
            DeclareLaunchArgument(
                "goal_tolerance",
                default_value="0.01",
                description="follow_joint_trajectory 终点关节误差（rad）",
            ),
            DeclareLaunchArgument(
                "enable_addmitance_controller",
                default_value="false",
                description="true：加载 Pinocchio，release_brake 后开 1 kHz sendTorque_rt 附加力矩环（拼写保持 addmitance）",
            ),
            DeclareLaunchArgument(
                "enable_cartesian_impedance",
                default_value="false",
                description="true：加载 Pinocchio，由 ~/start_cartesian_impedance 开 1 kHz 本机笛卡尔阻抗环。不能与导纳同时开启",
            ),
            DeclareLaunchArgument(
                "cartesian_stiffness",
                default_value="[800.0, 800.0, 800.0, 40.0, 40.0, 40.0]",
                description="末端坐标系 xyz、rpy 刚度，N/m 与 N·m/rad。2 cm 约 16 N，需高于关节摩擦",
            ),
            DeclareLaunchArgument(
                "cartesian_damping",
                default_value="[80.0, 80.0, 80.0, 2.5, 2.5, 2.5]",
                description="末端坐标系 xyz、rpy 阻尼，N·s/m 与 N·m·s/rad",
            ),
            DeclareLaunchArgument(
                "identification_output_root",
                default_value=os.path.expanduser("~/.ros/diana_identification"),
                description="动力学/负载辨识原始采集目录，对应 identification.output_root",
            ),
            DeclareLaunchArgument(
                "identification_max_samples",
                default_value="600000",
                description="单次辨识采集最多缓存的 SDK onState 样本数",
            ),
            DeclareLaunchArgument(
                "identification_endpoint_velocity_tolerance",
                default_value="0.02",
                description=(
                    "辨识轨迹首尾允许的最大关节速度（rad/s），"
                    "超限时在运动前拒绝"
                ),
            ),
            DeclareLaunchArgument(
                "admittance_torque_scale",
                default_value="0.0",
                description="叠加到 sendTorque_rt 上的 g(q) 系数。API 无绝对关节力矩，此为附加力矩；保持 0，1 会双重补偿并急停",
            ),
            DeclareLaunchArgument(
                "admittance_damping",
                default_value="[2.0, 2.0, 1.0, 1.0, 0.5, 0.5, 0.5]",
                description="7 轴阻尼 Nm·s/rad，控制律 τ = scale*g(q) − D⊙q̇",
            ),
            DeclareLaunchArgument(
                "admittance_cycle_hz",
                default_value="1000",
                description="导纳力矩环频率（Hz），默认 1 kHz",
            ),
            DeclareLaunchArgument(
                "admittance_send_duration",
                default_value="0.002",
                description="每次 sendTorque_rt 的保持时间 t（s），略大于 1 ms 周期",
            ),
            DeclareLaunchArgument(
                "admittance_velocity_limit",
                default_value="3.0",
                description="任一关节 |q̇| 超过此值（rad/s）则停环",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
