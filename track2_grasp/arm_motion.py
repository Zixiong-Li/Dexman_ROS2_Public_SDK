"""把一次 Dexman 左臂移动封装成一个可复用的函数。"""

from simple_moveit_control_example.left_arm_pose import (
    ARM_CONTROLLER,
    ARM_GROUP,
    PLANNING_LINK,
    palm_goal_as_planning_link,
)


def move_arm(robot, palm_pose):
    """给已初始化的 MoveIt 一个手掌目标，返回本次移动是否成功。

    palm_pose 是左手手掌的位置和朝向，以左臂底座 left_base_link 为参考。
    """
    # 用现有示例的换算函数，把手掌目标换成机械臂最后一节的目标。
    arm = robot.get_planning_component(ARM_GROUP)
    goal = palm_goal_as_planning_link(robot.get_robot_model(), palm_pose)

    # 从机械臂当前的位置开始规划。如果目标被拒绝，就结束这次移动。
    arm.set_start_state_to_current_state()
    if not arm.set_goal_state(pose_stamped_msg=goal, pose_link=PLANNING_LINK):
        return False

    # 算路线。只有算出路线后，才把它交给机械臂执行。
    plan_result = arm.plan()
    if not plan_result:
        return False

    execution_status = robot.execute(plan_result.trajectory, controllers=[ARM_CONTROLLER])
    return bool(execution_status)
