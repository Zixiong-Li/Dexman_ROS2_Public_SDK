"""Track 2 主流程，按 A 或 B 模式执行一次抓取并保存触觉数据。"""

import argparse
from datetime import datetime, timezone
from math import isfinite
from pathlib import Path

import yaml


def load_settings(path, mode="A"):
    with path.open(encoding="utf-8") as file:
        settings = yaml.safe_load(file)
    if not isinstance(settings, dict):
        raise ValueError("配置文件需要包含下面这些抓取参数。")

    tag_frame = settings.get("tag_frame")
    if not isinstance(tag_frame, str) or not tag_frame.strip():
        raise ValueError("请填写现场实际使用的 tag_frame（标签名）。")

    for name, size in (
        ("above_offset_xyz", 3),
        ("grasp_offset_xyz", 3),
        ("palm_orientation_xyzw", 4),
    ):
        values = settings.get(name)
        if not isinstance(values, list) or len(values) != size:
            raise ValueError(f"请在 {name} 填入 {size} 个数字。")
        if any(type(value) not in (int, float) or not isfinite(value) for value in values):
            raise ValueError(f"{name} 中的每一项都必须是数字。")

    for name in ("hand_duration_s", "hold_duration_s", "tactile_timeout_s"):
        value = settings.get(name)
        if type(value) not in (int, float) or not isfinite(value) or value <= 0:
            raise ValueError(f"请填写大于零的 {name}（秒）。")

    topic = settings.get("tactile_topic")
    if not isinstance(topic, str) or not topic.strip():
        raise ValueError("请填写现场手的 tactile_topic（触觉数据地址）。")
    sensor_index = settings.get("tactile_sensor_index")
    if type(sensor_index) is not int or not 0 <= sensor_index < 11:
        raise ValueError("请填写 tactile_sensor_index，取 0 到 10 的整数。")

    if mode == "B":
        threshold = settings.get("tactile_threshold_n")
        if type(threshold) not in (int, float) or not isfinite(threshold) or threshold <= 0:
            raise ValueError("B 组请填写大于零的 tactile_threshold_n（牛顿）。")

    for name in ("open_joints", "close_joints"):
        joints = settings.get(name)
        if not isinstance(joints, dict) or len(joints) != 13:
            raise ValueError(f"请为 {name} 配置左手的 13 个主动关节。")
        for joint, angle in joints.items():
            if type(angle) not in (int, float) or not isfinite(angle):
                raise ValueError(f"请填写 {name} 中 {joint} 的角度（弧度）。")

    if settings["open_joints"].keys() != settings["close_joints"].keys():
        raise ValueError("张开和合拢两组角度必须填写相同的关节名。")

    return settings


def load_moveit_config():
    """按 SDK 左臂示例的方式，加载实机模型和 MoveIt 参数。"""
    from ament_index_python.packages import get_package_share_directory
    from moveit_configs_utils import MoveItConfigsBuilder

    hardware = Path(get_package_share_directory("diana_hardware"))
    control = Path(get_package_share_directory("dexman_control"))
    example = Path(get_package_share_directory("simple_moveit_control_example"))
    config = (
        MoveItConfigsBuilder("dexman", package_name="dexman_moveit_ros2ctrl")
        .robot_description(
            file_path=str(hardware / "urdf/dexman.ros2_control.urdf.xacro"),
            mappings={
                "hardware_backend": "real",
                "left_hand": "dh13",
                "right_hand": "dh13",
                "controllers_file": str(control / "config/controllers.yaml"),
                "initial_positions_file": "",
            },
        )
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .moveit_cpp(file_path=str(example / "config/moveit_py.yaml"))
        .to_moveit_configs()
    )
    return config.to_dict()


def run_grasp(node, robot, tag_pose, settings, recorder):
    """码已经读到后，张开、接近、闭合、保持并提起。"""
    from .arm_motion import move_arm
    from .grasp_target import tag_to_palm_pose
    from .hand_motion import close_hand_with_feedback, move_hand

    orientation = settings["palm_orientation_xyzw"]
    above_pose = tag_to_palm_pose(tag_pose, settings["above_offset_xyz"], orientation)
    grasp_pose = tag_to_palm_pose(tag_pose, settings["grasp_offset_xyz"], orientation)
    duration = settings["hand_duration_s"]

    print("1. 张开手")
    if not move_hand(node, settings["open_joints"], duration):
        return False

    print("2. 把手移到物体上方")
    if not move_arm(robot, above_pose):
        return False

    print("3. 把手移到抓取位置")
    if not move_arm(robot, grasp_pose):
        return False

    print("4. 合拢手指")
    if not recorder.wait_for_sample():
        recorder.close_result = "no_tactile_before_close"
        print("闭合前没有收到有效触觉读数。")
        return False

    recorder.start_closing()
    if recorder.threshold_n is None:
        reached_target = move_hand(node, settings["close_joints"], duration)
        recorder.close_result = "target_position" if reached_target else "hand_motion_failed"
    elif recorder.preclose_force_n >= recorder.threshold_n:
        recorder.close_result = "threshold_before_close"
        print("闭合前的读数已达到阈值，请检查手是否已经接触物体。")
        return False
    else:
        recorder.close_result = close_hand_with_feedback(
            node, settings["close_joints"], duration, recorder.stop_reason
        )

    print(f"闭合结束原因 {recorder.close_result}")
    if recorder.close_result not in ("target_position", "tactile_threshold"):
        return False

    print("5. 保持并继续记录触觉")
    if not recorder.record_hold(settings["hold_duration_s"]):
        print("闭合或保持阶段的触觉记录不完整。")
        return False

    print("6. 提起，回到上方的位置")
    return move_arm(robot, above_pose)


def main():
    parser = argparse.ArgumentParser(description="运行一次 A 或 B 组抓取，并保存触觉数据。")
    parser.add_argument(
        "--config", type=Path, default=Path(__file__).with_name("grasp_settings.yaml")
    )
    parser.add_argument("--mode", choices=("A", "B"), default="A")
    parser.add_argument(
        "--output-dir", type=Path, default=Path(__file__).with_name("results")
    )
    args = parser.parse_args()
    try:
        settings = load_settings(args.config, args.mode)
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))

    import rclpy
    from moveit.planning import MoveItPy

    from .read_tag_position import wait_for_tag_pose
    from .tactile_recording import TactileRecorder

    moveit_config = load_moveit_config()
    rclpy.init(args=[])
    node = rclpy.create_node("track2_grasp")
    try:
        robot = MoveItPy(node_name="track2_grasp_moveit", config_dict=moveit_config)
        tag_pose = wait_for_tag_pose(node, "left_base_link", settings["tag_frame"])
        if tag_pose is None:
            print(f"没读到标签 {settings['tag_frame']} 相对于左臂底座的位置。")
            return 1

        trial_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        trial_dir = args.output_dir / f"{trial_id}_{args.mode}"
        trial_dir.mkdir(parents=True)
        recorder = TactileRecorder(
            node,
            settings["tactile_topic"],
            settings["tactile_sensor_index"],
            settings["tactile_threshold_n"] if args.mode == "B" else None,
            settings["tactile_timeout_s"],
        )
        lifted = False
        try:
            lifted = run_grasp(node, robot, tag_pose, settings, recorder)
            print("机械臂完成提起动作。" if lifted else "上一步未完成，本轮结束。")
            return 0 if lifted else 1
        finally:
            peak = recorder.save(trial_dir, args.mode, args.config, lifted)
            print("没录到接触力。" if peak is None else f"实测接触力峰值 {peak:.3f} N")
            print(f"触觉记录已保存到 {trial_dir}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
