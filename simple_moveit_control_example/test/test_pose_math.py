import numpy as np

from simple_moveit_control_example.pose_math import (
    matrix_to_quaternion,
    planning_pose_for_tip,
    pose_to_matrix,
    quaternion_to_matrix,
)


def test_quaternion_roundtrip():
    quaternion = (0.1, -0.2, 0.3, 0.9)
    quaternion = tuple(value / np.linalg.norm(quaternion) for value in quaternion)
    recovered = matrix_to_quaternion(quaternion_to_matrix(quaternion))
    assert np.allclose(np.abs(np.dot(quaternion, recovered)), 1.0)


def test_planning_tip_cancels_fixed_tcp_offset():
    tip_to_tcp = np.eye(4)
    tip_to_tcp[2, 3] = 0.05
    tcp_in_frame = pose_to_matrix((0.4, -0.1, 0.5), (0.0, 0.0, 0.0, 1.0))
    tip_in_frame = planning_pose_for_tip(tcp_in_frame, tip_to_tcp)
    assert np.allclose(tip_in_frame[:3, 3], (0.4, -0.1, 0.45))
    assert np.allclose(tip_in_frame @ tip_to_tcp, tcp_in_frame)
