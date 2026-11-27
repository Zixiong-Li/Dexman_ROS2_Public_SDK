"""Solve the constrained Dexman dual-arm installation from hand-eye results.

The easy_handeye2 ``eye_on_base`` result is the transform
``robot_base_frame -> tracking_base_frame``.  This module deliberately keeps
that raw result separate from the URDF installation result: both arm results
are inverted into the camera frame, the table plane defines ``base_link``,
and only then are the two fixed-joint origins generated.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml


EPS = 1.0e-10


def _finite_vector(value: Any, size: int, name: str) -> np.ndarray:
    array = np.asarray(value, dtype=float).reshape(-1)
    if array.size != size or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain {size} finite numbers")
    return array


def quaternion_to_matrix(quaternion: Any) -> np.ndarray:
    """Convert a geometry_msgs quaternion in [x,y,z,w] order to a matrix."""
    q = _finite_vector(quaternion, 4, "quaternion")
    norm = np.linalg.norm(q)
    if norm < EPS:
        raise ValueError("quaternion has zero length")
    x, y, z, w = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def matrix_to_quaternion(matrix: np.ndarray) -> list[float]:
    """Convert a proper rotation matrix to [x,y,z,w]."""
    r = _proper_rotation(matrix, "rotation")
    trace = float(np.trace(r))
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(max(EPS, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) * 2
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(max(EPS, 1.0 + r[1, 1] - r[0, 0] - r[2, 2])) * 2
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(max(EPS, 1.0 + r[2, 2] - r[0, 0] - r[1, 1])) * 2
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    q = np.asarray([x, y, z, w], dtype=float)
    if q[3] < 0:
        q = -q
    return q.tolist()


def _proper_rotation(matrix: Any, name: str) -> np.ndarray:
    r = np.asarray(matrix, dtype=float)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)):
        raise ValueError(f"{name} must be a finite 3x3 matrix")
    # Calibration rotations should already be orthogonal.  SVD removes tiny
    # numerical drift, while an explicitly reflected matrix is rejected.
    if np.linalg.det(r) <= 0:
        raise ValueError(f"{name} is not a right-handed rotation (det <= 0)")
    u, _, vh = np.linalg.svd(r)
    corrected = u @ vh
    if np.linalg.det(corrected) <= 0:
        raise ValueError(f"{name} cannot be projected to a right-handed rotation")
    return corrected


def matrix_to_rpy(matrix: Any) -> list[float]:
    """Return URDF's fixed-axis roll, pitch, yaw for Rz(yaw)Ry(pitch)Rx(roll)."""
    r = _proper_rotation(matrix, "rotation")
    sy = math.hypot(float(r[0, 0]), float(r[1, 0]))
    if sy > 1.0e-8:
        roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
        pitch = math.atan2(float(-r[2, 0]), sy)
        yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    else:
        roll = math.atan2(float(-r[1, 2]), float(r[1, 1]))
        pitch = math.atan2(float(-r[2, 0]), sy)
        yaw = 0.0
    return [float(roll), float(pitch), float(yaw)]


def make_transform(translation: Any, rotation: Any) -> np.ndarray:
    t = _finite_vector(translation, 3, "translation")
    r = quaternion_to_matrix(rotation)
    result = np.eye(4)
    result[:3, :3] = r
    result[:3, 3] = t
    return result


def invert_transform(transform: np.ndarray) -> np.ndarray:
    r = transform[:3, :3]
    t = transform[:3, 3]
    result = np.eye(4)
    result[:3, :3] = r.T
    result[:3, 3] = -r.T @ t
    return result


def _transform_from_calib(data: dict[str, Any], path: Path) -> tuple[np.ndarray, dict[str, Any]]:
    if not isinstance(data, dict) or not isinstance(data.get("parameters"), dict):
        raise ValueError(f"{path}: expected easy_handeye2 YAML with parameters")
    params = data["parameters"]
    if params.get("calibration_type") != "eye_on_base":
        raise ValueError(f"{path}: calibration_type must be eye_on_base")
    transform = data.get("transform")
    if not isinstance(transform, dict):
        raise ValueError(f"{path}: missing transform")
    translation = transform.get("translation")
    rotation = transform.get("rotation")
    if not isinstance(translation, dict) or not isinstance(rotation, dict):
        raise ValueError(f"{path}: transform must contain translation and rotation mappings")
    t = [translation.get(axis) for axis in ("x", "y", "z")]
    q = [rotation.get(axis) for axis in ("x", "y", "z", "w")]
    return make_transform(t, q), params


def _load_yaml(path: Path) -> dict[str, Any]:
    with path.open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: YAML root must be a mapping")
    return data


def _plane(data: dict[str, Any], path: Path) -> tuple[np.ndarray, np.ndarray]:
    point = _finite_vector(data.get("point"), 3, f"{path}: point")
    normal = _finite_vector(data.get("normal"), 3, f"{path}: normal")
    norm = np.linalg.norm(normal)
    if norm < EPS:
        raise ValueError(f"{path}: normal has zero length")
    sample_count = data.get("sample_count")
    if sample_count is not None and int(sample_count) < 3:
        raise ValueError(f"{path}: table plane has fewer than 3 samples")
    warnings = data.get("warnings") or []
    if warnings:
        raise ValueError(f"{path}: table plane was marked unstable: {warnings[0]}")
    return point, normal / norm


def _angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    value = float(np.clip(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)), -1.0, 1.0))
    return math.degrees(math.acos(value))


def _vec(values: np.ndarray) -> list[float]:
    return [float(v) for v in np.asarray(values).reshape(-1)]


def solve_installation(
    left_data: dict[str, Any], right_data: dict[str, Any], plane_data: dict[str, Any],
    *, left_path: str = "left", right_path: str = "right", plane_path: str = "plane",
) -> dict[str, Any]:
    left_t, left_params = _transform_from_calib(left_data, Path(left_path))
    right_t, right_params = _transform_from_calib(right_data, Path(right_path))
    point, z_axis = _plane(plane_data, Path(plane_path))

    if left_params.get("name") == right_params.get("name"):
        raise ValueError("left and right hand-eye calibration names must be different")
    for field in ("tracking_base_frame", "tracking_marker_frame"):
        if left_params.get(field) != right_params.get(field):
            raise ValueError(f"left/right {field} do not match")
    tracking_frame = left_params.get("tracking_base_frame")
    marker_frame = left_params.get("tracking_marker_frame")
    plane_frame = plane_data.get("tracking_base_frame", tracking_frame)
    plane_marker_frame = plane_data.get("tracking_marker_frame", marker_frame)
    if tracking_frame and plane_frame != tracking_frame:
        raise ValueError(f"table plane frame {plane_frame!r} does not match {tracking_frame!r}")
    if marker_frame and plane_marker_frame != marker_frame:
        raise ValueError(
            f"table plane marker frame {plane_marker_frame!r} does not match {marker_frame!r}"
        )
    if left_params.get("robot_base_frame") != "left_base_link":
        raise ValueError("left hand-eye robot_base_frame must be left_base_link")
    if right_params.get("robot_base_frame") != "right_base_link":
        raise ValueError("right hand-eye robot_base_frame must be right_base_link")

    # eye_on_base gives T_robot_base_camera. Invert to get camera-frame base origins.
    camera_to_left = invert_transform(left_t)
    camera_to_right = invert_transform(right_t)
    p_left = camera_to_left[:3, 3]
    p_right = camera_to_right[:3, 3]
    measured_line = p_left - p_right
    measured_separation = float(np.linalg.norm(measured_line))
    if measured_separation < 1.0e-3:
        raise ValueError("left/right base origins are degenerate (distance < 1 mm)")

    raw_y = measured_line / measured_separation
    # The marker normal has a sign ambiguity.  Select +Z so the arms lie above
    # the measured table plane; this is also the convention used by base_link.
    midpoint_raw = (p_left + p_right) / 2.0
    if float(np.dot(midpoint_raw - point, z_axis)) < 0:
        z_axis = -z_axis
    line_plane_angle = abs(90.0 - _angle_deg(raw_y, z_axis))
    if line_plane_angle > 15.0:
        raise ValueError(
            f"base separation is not parallel to the table plane: {line_plane_angle:.2f} deg from 90 deg"
        )
    projected_line = measured_line - np.dot(measured_line, z_axis) * z_axis
    separation = float(np.linalg.norm(projected_line))
    if separation < 1.0e-3:
        raise ValueError("left/right base origins are degenerate after table-plane projection")
    y_axis = projected_line / separation
    # x = y cross z produces a right-handed [x y z] basis.
    x_axis = np.cross(y_axis, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    base_axes_in_camera = np.column_stack((x_axis, y_axis, z_axis))
    if np.linalg.det(base_axes_in_camera) <= 0:
        raise ValueError("constructed base_link axes are not right-handed")

    base_origin_camera = midpoint_raw - z_axis * np.dot(midpoint_raw - point, z_axis)
    camera_to_base = np.eye(4)
    camera_to_base[:3, :3] = base_axes_in_camera.T
    camera_to_base[:3, 3] = -base_axes_in_camera.T @ base_origin_camera

    # Rebuild positions from the structural constraints instead of copying
    # noisy measured translations.  The base-link origin is on the table
    # normal through the measured midpoint, X is zero for both arm bases, and
    # Y follows the projection of the arm-base line onto the table plane.
    #
    # Do not force the two Z values to be equal.  In a real installation the
    # two pedestals may have a genuine height mismatch; preserving it is more
    # useful than hiding it as calibration noise.  With different Z values,
    # the full 3-D segment between the bases cannot be parallel to base_link Y
    # while Y remains tangent to the table plane.  Therefore the explicit
    # convention is: base_link Y is parallel to the *table-plane projection*
    # of the measured separation, while each arm's measured Z is retained.
    base_to_left_measured = camera_to_base @ camera_to_left
    base_to_right_measured = camera_to_base @ camera_to_right
    left_r = _proper_rotation(base_to_left_measured[:3, :3], "left base rotation")
    right_r = _proper_rotation(base_to_right_measured[:3, :3], "right base rotation")
    left_height = float(base_to_left_measured[2, 3])
    right_height = float(base_to_right_measured[2, 3])
    half_separation = separation / 2.0
    left_xyz = np.array([0.0, half_separation, left_height])
    right_xyz = np.array([0.0, -half_separation, right_height])
    reconstructed_y = np.array([0.0, 1.0, 0.0])
    full_line = left_xyz - right_xyz
    full_line_y_angle = math.degrees(
        math.atan2(abs(float(full_line[2])), max(EPS, abs(float(full_line[1]))))
    )

    warnings: list[str] = []
    if full_line_y_angle > 5.0:
        warnings.append(
            "full 3-D left/right base line differs from base_link Y by more than 5 deg "
            "because of the measured height difference"
        )
    if abs(float(left_xyz[0] + right_xyz[0])) > 0.01:
        warnings.append("left/right X coordinates are not symmetric within 10 mm")
    if abs(float(left_xyz[2] - right_xyz[2])) > 0.01:
        warnings.append("left/right Z coordinates differ by more than 10 mm")

    left_z_angle = min(_angle_deg(left_r[:, 2], np.array([0.0, 0.0, 1.0])),
                       _angle_deg(-left_r[:, 2], np.array([0.0, 0.0, 1.0])))
    right_z_angle = min(_angle_deg(right_r[:, 2], np.array([0.0, 0.0, 1.0])),
                        _angle_deg(-right_r[:, 2], np.array([0.0, 0.0, 1.0])))
    if left_z_angle > 15 or right_z_angle > 15:
        warnings.append("measured arm-base Z axes are more than 15 deg from base_link Z")

    return {
        "version": 2,
        "profile_type": "dexman_installation",
        "installation_model": "independent_z",
        "source": {
            "left_handeye": str(left_path),
            "right_handeye": str(right_path),
            "table_plane": str(plane_path),
            "tracking_base_frame": tracking_frame,
            "tracking_marker_frame": marker_frame,
        },
        "frames": {
            "base_frame": "base_link",
            "left_base_frame": "left_base_link",
            "right_base_frame": "right_base_link",
        },
        "installation": {
            "left_base_joint": {"parent": "base_link", "child": "left_base_link", "xyz": _vec(left_xyz), "rpy": matrix_to_rpy(left_r), "quaternion_xyzw": matrix_to_quaternion(left_r)},
            "right_base_joint": {"parent": "base_link", "child": "right_base_link", "xyz": _vec(right_xyz), "rpy": matrix_to_rpy(right_r), "quaternion_xyzw": matrix_to_quaternion(right_r)},
        },
        "base_link_to_camera_top_link": {
            "parent": "base_link", "child": tracking_frame or "camera_top_link",
            "xyz": _vec(camera_to_base[:3, 3]),
            "rpy": matrix_to_rpy(camera_to_base[:3, :3]),
            "quaternion_xyzw": matrix_to_quaternion(camera_to_base[:3, :3]),
        },
        "geometry": {
            "table_point_tracking": _vec(point),
            "table_normal_tracking": _vec(z_axis),
            "base_origin_tracking": _vec(base_origin_camera),
            "left_base_origin_tracking": _vec(p_left),
            "right_base_origin_tracking": _vec(p_right),
            "base_separation_m": separation,
            "measured_base_separation_m": measured_separation,
            "projected_base_separation_m": separation,
            "line_to_table_normal_angle_deg": line_plane_angle,
            "full_3d_base_line_to_base_y_angle_deg": full_line_y_angle,
            "left_right_midpoint_height_above_table_m": float((left_height + right_height) / 2.0),
            "left_base_height_above_table_m": left_height,
            "right_base_height_above_table_m": right_height,
            "raw_left_right_height_difference_m": float(np.dot(p_left - p_right, z_axis)),
        },
        "quality": {
            "warnings": warnings,
            "table_sample_count": plane_data.get("sample_count"),
            "table_translation_std_m": plane_data.get("translation_std_m"),
            "table_angular_std_deg": plane_data.get("angular_std_deg"),
        },
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--left-handeye", required=True, type=Path)
    parser.add_argument("--right-handeye", required=True, type=Path)
    parser.add_argument("--table-plane", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        result = solve_installation(
            _load_yaml(args.left_handeye), _load_yaml(args.right_handeye), _load_yaml(args.table_plane),
            left_path=str(args.left_handeye), right_path=str(args.right_handeye), plane_path=str(args.table_plane),
        )
        args.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = args.output.with_name(args.output.name + ".tmp")
        with temporary.open("w", encoding="utf-8") as stream:
            yaml.safe_dump(result, stream, sort_keys=False, allow_unicode=True)
        temporary.replace(args.output)
        print(f"Wrote installation profile: {args.output}")
        for warning in result["quality"]["warnings"]:
            print(f"WARNING: {warning}")
        return 0
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
