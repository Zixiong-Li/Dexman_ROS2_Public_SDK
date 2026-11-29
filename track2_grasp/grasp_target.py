"""根据标签的位置和朝向，计算左手手掌的目标。"""

from geometry_msgs.msg import Pose

from simple_moveit_control_example.pose_math import matrix_to_pose, pose_to_matrix


def tag_to_palm_pose(tag_pose, offset_xyz, palm_orientation_xyzw):
    """返回可交给 move_arm 的手掌目标。

    tag_pose 以左臂底座为参考。
    offset_xyz 和 palm_orientation_xyzw 描述手掌相对于标签的目标位置和朝向。
    位置偏移用米，朝向用四元数 (x, y, z, w)。
    """
    if tag_pose.header.frame_id != "left_base_link":
        raise ValueError("请先用 left_base_link 作为参考读取标签位姿。")

    position = tag_pose.pose.position
    orientation = tag_pose.pose.orientation
    base_to_tag = pose_to_matrix(
        (position.x, position.y, position.z),
        (orientation.x, orientation.y, orientation.z, orientation.w),
    )
    tag_to_palm = pose_to_matrix(offset_xyz, palm_orientation_xyzw)

    # 先从底座到标签，再从标签到手掌，得到手掌相对于底座的目标。
    base_to_palm = base_to_tag @ tag_to_palm
    xyz, xyzw = matrix_to_pose(base_to_palm)

    palm_pose = Pose()
    palm_pose.position.x, palm_pose.position.y, palm_pose.position.z = xyz
    (
        palm_pose.orientation.x,
        palm_pose.orientation.y,
        palm_pose.orientation.z,
        palm_pose.orientation.w,
    ) = xyzw
    return palm_pose
