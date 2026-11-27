"""Plan one pose for the left palm and execute it on the left arm."""

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from rclpy.logging import get_logger

from simple_moveit_control_example.pose_math import (
    matrix_to_pose,
    planning_pose_for_tip,
    pose_to_matrix,
)

ARM_GROUP = "LeftArm"
ARM_CONTROLLER = "left_arm_controller"
# LeftArm's kinematics solver ends at left_link7. The palm is a fixed child of
# that link, so a palm target is converted into the equivalent link7 pose.
PLANNING_LINK = "left_link7"
TCP_LINK = "left_palm_link"
POSE_FRAME = "left_base_link"

# TODO(geometry): set this to True after target_palm_pose() contains a real pose.
# Until then the node exits and does not command the arm.
POSE_READY = False


def target_palm_pose():
    """Target pose of left_palm_link, expressed in left_base_link.

    TODO(geometry): fill position in meters and orientation as a unit
    quaternion (x, y, z, w). This pose is the palm TCP, not left_link7.
    """
    pose = Pose()
    pose.position.x = 0.0
    pose.position.y = 0.0
    pose.position.z = 0.0
    pose.orientation.x = 0.0
    pose.orientation.y = 0.0
    pose.orientation.z = 0.0
    pose.orientation.w = 1.0
    return pose


def _tip_to_tcp(robot_model):
    state = RobotState(robot_model)
    state.update()
    tip = np.asarray(state.get_global_link_transform(PLANNING_LINK), dtype=float)
    tcp = np.asarray(state.get_global_link_transform(TCP_LINK), dtype=float)
    return np.linalg.inv(tip) @ tcp


def palm_goal_as_planning_link(robot_model, palm_pose):
    """Return the left_link7 pose, in POSE_FRAME, that places the palm on palm_pose."""
    state = RobotState(robot_model)
    state.update()
    frame = np.asarray(state.get_global_link_transform(POSE_FRAME), dtype=float)
    palm = pose_to_matrix(
        (palm_pose.position.x, palm_pose.position.y, palm_pose.position.z),
        (
            palm_pose.orientation.x,
            palm_pose.orientation.y,
            palm_pose.orientation.z,
            palm_pose.orientation.w,
        ),
    )
    palm_in_model = frame @ palm
    tip_in_model = planning_pose_for_tip(palm_in_model, _tip_to_tcp(robot_model))
    tip_in_frame = np.linalg.inv(frame) @ tip_in_model
    position, quaternion = matrix_to_pose(tip_in_frame)
    goal = PoseStamped()
    goal.header.frame_id = POSE_FRAME
    goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = position
    (
        goal.pose.orientation.x,
        goal.pose.orientation.y,
        goal.pose.orientation.z,
        goal.pose.orientation.w,
    ) = quaternion
    return goal


def main():
    rclpy.init()
    logger = get_logger("simple_moveit_control_example")
    if not POSE_READY:
        logger.error(
            "target_palm_pose() is still the placeholder. Fill the Geometry/Pose "
            "TODO, set POSE_READY = True, then run this node again."
        )
        rclpy.shutdown()
        return 1

    try:
        robot = MoveItPy(node_name="simple_moveit_control_example")
        arm = robot.get_planning_component(ARM_GROUP)
        palm_pose = target_palm_pose()
        goal = palm_goal_as_planning_link(robot.get_robot_model(), palm_pose)
        logger.info(
            "Planning %s so %s reaches [%.4f, %.4f, %.4f] in %s"
            % (
                ARM_GROUP,
                TCP_LINK,
                palm_pose.position.x,
                palm_pose.position.y,
                palm_pose.position.z,
                POSE_FRAME,
            )
        )
        arm.set_start_state_to_current_state()
        if not arm.set_goal_state(pose_stamped_msg=goal, pose_link=PLANNING_LINK):
            logger.error("MoveIt rejected the %s pose goal" % PLANNING_LINK)
            return 1
        plan_result = arm.plan()
        if not plan_result:
            logger.error("Left arm planning failed")
            return 1
        logger.info("Executing on %s" % ARM_CONTROLLER)
        executed = robot.execute(plan_result.trajectory, controllers=[ARM_CONTROLLER])
        if executed is False:
            logger.error("Left arm execution failed")
            return 1
        return 0
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
