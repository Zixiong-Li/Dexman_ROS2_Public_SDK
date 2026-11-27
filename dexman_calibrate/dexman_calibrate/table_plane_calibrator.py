"""Capture a stable AprilTag pose and write a table plane YAML profile."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import tf2_ros


def _quat_matrix(q):
    q = np.asarray([q.x, q.y, q.z, q.w], dtype=float)
    q /= np.linalg.norm(q)
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def _quat_matrix_array(q):
    q = np.asarray(q, dtype=float)
    q /= np.linalg.norm(q)
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def _mean_quaternion(quaternions):
    reference = quaternions[0]
    aligned = [q if np.dot(reference, q) >= 0 else -q for q in quaternions]
    q = np.sum(aligned, axis=0)
    q /= np.linalg.norm(q)
    return q


class TablePlaneCalibrator(Node):
    def __init__(self):
        super().__init__("dexman_table_plane_calibrator")
        self.declare_parameter("tracking_base_frame", "camera_top_link")
        self.declare_parameter("tracking_marker_frame", "apriltag_marker_top")
        self.declare_parameter("output", "~/.ros2/dexman_calibrate/table_plane.yaml")
        self.declare_parameter("sample_count", 100)
        self.declare_parameter("sample_period_s", 0.05)
        self.declare_parameter("marker_to_table_offset_m", [0.0, 0.0, 0.0])
        self.declare_parameter("min_translation_std_m", 0.005)
        self.declare_parameter("min_angular_std_deg", 3.0)
        self.base = self.get_parameter("tracking_base_frame").value
        self.marker = self.get_parameter("tracking_marker_frame").value
        self.output = Path(str(self.get_parameter("output").value)).expanduser()
        self.target_count = int(self.get_parameter("sample_count").value)
        raw_offset = self.get_parameter("marker_to_table_offset_m").value
        if isinstance(raw_offset, str):
            raw_offset = yaml.safe_load(raw_offset)
        self.offset = np.asarray(raw_offset, dtype=float)
        if self.offset.size != 3 or not np.all(np.isfinite(self.offset)):
            raise ValueError("marker_to_table_offset_m must have three values")
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.samples = []
        self.timer = self.create_timer(float(self.get_parameter("sample_period_s").value), self._sample)
        if self.target_count < 3:
            raise ValueError("sample_count must be at least 3")
        self.get_logger().info(f"Capturing {self.target_count} samples of {self.base} -> {self.marker}")

    def _sample(self):
        try:
            tf = self.buffer.lookup_transform(self.base, self.marker, rclpy.time.Time())
        except Exception as exc:  # TF can be unavailable during startup.
            self.get_logger().debug(f"Waiting for marker TF: {exc}")
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        qv = np.asarray([q.x, q.y, q.z, q.w], dtype=float)
        norm = np.linalg.norm(qv)
        if norm < 1.0e-9:
            return
        qv /= norm
        r = _quat_matrix(q)
        marker_point = np.asarray([t.x, t.y, t.z], dtype=float)
        table_point = marker_point + r @ self.offset
        self.samples.append((marker_point, table_point, qv, r))
        if len(self.samples) >= self.target_count:
            self._finish()

    def _finish(self):
        self.timer.cancel()
        marker_points = np.asarray([x[0] for x in self.samples])
        table_points = np.asarray([x[1] for x in self.samples])
        quaternions = [x[2] for x in self.samples]
        mean_marker = np.mean(marker_points, axis=0)
        mean_point = np.mean(table_points, axis=0)
        mean_q = _mean_quaternion(quaternions)
        # The marker +Z direction is the plane normal.  Keep it pointing from
        # the table toward the robot/camera whenever possible; the solver also
        # handles the remaining sign ambiguity from the two arm origins.
        mean_r = _quat_matrix_array(mean_q)
        normal = mean_r[:, 2]
        if normal[2] < 0:
            normal = -normal
        translation_std = float(np.sqrt(np.mean(np.sum((marker_points - mean_marker) ** 2, axis=1))))
        angular = []
        for q in quaternions:
            dot = abs(float(np.clip(np.dot(mean_q, q), -1, 1)))
            angular.append(2 * math.degrees(math.acos(dot)))
        angular_std = float(np.std(angular))
        min_t = float(self.get_parameter("min_translation_std_m").value)
        max_a = float(self.get_parameter("min_angular_std_deg").value)
        warnings = []
        if translation_std > min_t:
            warnings.append(f"translation RMS {translation_std:.6f} m exceeds {min_t:.6f} m")
        if angular_std > max_a:
            warnings.append(f"angular std {angular_std:.3f} deg exceeds {max_a:.3f} deg")
        result = {
            "version": 1,
            "tracking_base_frame": self.base,
            "tracking_marker_frame": self.marker,
            "point": [float(x) for x in mean_point],
            "normal": [float(x) for x in normal],
            "marker_to_table_offset_m": [float(x) for x in self.offset],
            "sample_count": len(self.samples),
            "translation_std_m": translation_std,
            "angular_std_deg": angular_std,
            "warnings": warnings,
        }
        self.output.parent.mkdir(parents=True, exist_ok=True)
        temp = self.output.with_name(self.output.name + ".tmp")
        with temp.open("w", encoding="utf-8") as stream:
            yaml.safe_dump(result, stream, sort_keys=False, allow_unicode=True)
        temp.replace(self.output)
        self.get_logger().info(f"Wrote table plane profile to {self.output}")
        for warning in warnings:
            self.get_logger().warn(warning)
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = TablePlaneCalibrator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
    return 0
