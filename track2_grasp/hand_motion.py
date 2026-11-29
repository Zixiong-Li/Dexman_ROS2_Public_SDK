"""让 DexH13 左手的手指移动到一组指定角度。"""

from math import isfinite

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectoryPoint


def move_hand(node, joint_positions, duration_s):
    """给左手的 13 个主动关节一个目标，返回控制器是否报告到位。

    joint_positions 是「关节名: 目标角度」的字典，角度单位为弧度。
    duration_s 是希望用多少秒完成这一段动作。从主流程调用本函数。
    """
    return _move_hand(node, joint_positions, duration_s) == "target_position"


def close_hand_with_feedback(node, joint_positions, duration_s, stop_reason):
    """闭合时检查触觉。返回完成闭合、触觉停止或失败的原因。"""
    return _move_hand(node, joint_positions, duration_s, stop_reason)


def _move_hand(node, joint_positions, duration_s, stop_reason=None):
    positions = [float(angle) for angle in joint_positions.values()]
    if len(positions) != 13 or not all(isfinite(angle) for angle in positions):
        raise ValueError("请为左手的 13 个主动关节各提供一个有效的目标角度。")
    if not isfinite(duration_s) or duration_s <= 0:
        raise ValueError("动作时间必须是大于零的秒数。")

    # 把这一组目标角度和动作时间放进控制器认识的消息里。
    point = JointTrajectoryPoint()
    point.positions = positions
    point.time_from_start = Duration(seconds=duration_s).to_msg()

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(joint_positions)
    goal.trajectory.points = [point]

    client = ActionClient(node, FollowJointTrajectory, "/left_hand_controller/follow_joint_trajectory")
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            return "controller_unavailable"

        # 先确认控制器接单，再等它报告手指是否到位。
        goal_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, goal_future)
        goal_handle = goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return "goal_rejected"

        result_future = goal_handle.get_result_async()
        requested_stop = None
        if stop_reason is None:
            rclpy.spin_until_future_complete(node, result_future)
        else:
            while rclpy.ok() and not result_future.done():
                requested_stop = stop_reason()
                if requested_stop:
                    # 控制器取消当前闭合动作，转入保持位置。
                    goal_handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, result_future, timeout_sec=2.0)
                    break
                rclpy.spin_once(node, timeout_sec=0.02)

        response = result_future.result() if result_future.done() else None
        if requested_stop and response is None:
            return "stop_not_confirmed"
        if requested_stop == "tactile_timeout":
            return requested_stop
        if requested_stop and response.status == GoalStatus.STATUS_CANCELED:
            return requested_stop
        if (
            response is not None
            and response.status == GoalStatus.STATUS_SUCCEEDED
            and response.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        ):
            return "target_position"
        return "hand_motion_failed"
    finally:
        client.destroy()
