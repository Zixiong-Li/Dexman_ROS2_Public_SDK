"""Pose conversions that do not import ROS."""

import numpy as np

def quaternion_to_matrix(xyzw):
    """Return a 3x3 rotation matrix from a quaternion (x, y, z, w)."""
    x, y, z, w = (float(value) for value in xyzw)
    norm = x * x + y * y + z * z + w * w
    if norm < 1e-12:
        raise ValueError("orientation quaternion has zero length")
    scale = 2.0 / norm
    xx, yy, zz = x * x * scale, y * y * scale, z * z * scale
    xy, xz, yz = x * y * scale, x * z * scale, y * z * scale
    wx, wy, wz = w * x * scale, w * y * scale, w * z * scale
    return np.array(
        [
            [1.0 - (yy + zz), xy - wz, xz + wy],
            [xy + wz, 1.0 - (xx + zz), yz - wx],
            [xz - wy, yz + wx, 1.0 - (xx + yy)],
        ],
        dtype=float,
    )


def matrix_to_quaternion(rotation):
    """Return a quaternion (x, y, z, w) from a 3x3 rotation matrix."""
    trace = float(rotation[0, 0] + rotation[1, 1] + rotation[2, 2])
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rotation[2, 1] - rotation[1, 2]) / scale
        y = (rotation[0, 2] - rotation[2, 0]) / scale
        z = (rotation[1, 0] - rotation[0, 1]) / scale
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = np.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        w = (rotation[2, 1] - rotation[1, 2]) / scale
        x = 0.25 * scale
        y = (rotation[0, 1] + rotation[1, 0]) / scale
        z = (rotation[0, 2] + rotation[2, 0]) / scale
    elif rotation[1, 1] > rotation[2, 2]:
        scale = np.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        w = (rotation[0, 2] - rotation[2, 0]) / scale
        x = (rotation[0, 1] + rotation[1, 0]) / scale
        y = 0.25 * scale
        z = (rotation[1, 2] + rotation[2, 1]) / scale
    else:
        scale = np.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        w = (rotation[1, 0] - rotation[0, 1]) / scale
        x = (rotation[0, 2] + rotation[2, 0]) / scale
        y = (rotation[1, 2] + rotation[2, 1]) / scale
        z = 0.25 * scale
    quaternion = np.array([x, y, z, w], dtype=float)
    quaternion /= np.linalg.norm(quaternion)
    return tuple(float(value) for value in quaternion)


def pose_to_matrix(position, quaternion):
    """Build T_frame_link from a position and an (x, y, z, w) quaternion."""
    transform = np.eye(4)
    transform[:3, :3] = quaternion_to_matrix(quaternion)
    transform[:3, 3] = np.asarray(position, dtype=float)
    return transform


def matrix_to_pose(transform):
    """Return (position xyz, quaternion xyzw) from a 4x4 transform."""
    position = tuple(float(value) for value in transform[:3, 3])
    quaternion = matrix_to_quaternion(transform[:3, :3])
    return position, quaternion


def planning_pose_for_tip(tcp_in_frame, tip_to_tcp):
    """Pose of the planning tip that puts the TCP on tcp_in_frame.

    tcp_in_frame is T_frame_tcp. tip_to_tcp is the rigid T_tip_tcp.
    The result is T_frame_tip.
    """
    return tcp_in_frame @ np.linalg.inv(tip_to_tcp)
