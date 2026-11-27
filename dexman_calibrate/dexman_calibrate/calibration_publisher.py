"""Publish a saved easy_handeye2 calibration, waiting for it if necessary."""

from __future__ import annotations

import geometry_msgs.msg
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import tf2_ros

from easy_handeye2.handeye_calibration import load_calibration


class CalibrationPublisher(Node):
    def __init__(self):
        super().__init__("dexman_calibration_publisher")
        self.declare_parameter("name", "top_camera_cal")
        self.name = str(self.get_parameter("name").value)
        self.published = False
        self.broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.timer = self.create_timer(1.0, self._try_publish)
        self._try_publish()

    def _try_publish(self):
        if self.published:
            return
        try:
            calibration = load_calibration(self.name)
        except (OSError, ValueError, KeyError) as exc:
            self.get_logger().info(f"Waiting for calibration {self.name!r}: {exc}")
            return
        parameters = calibration.parameters
        if parameters.calibration_type != "eye_on_base":
            raise ValueError(
                f"{self.name!r} is not an eye_on_base calibration; "
                "top-camera publishing requires base_link -> camera_top_link"
            )
        if parameters.robot_base_frame != "base_link":
            raise ValueError(
                f"{self.name!r} uses robot base {parameters.robot_base_frame!r}; "
                "expected base_link for an independent top-camera calibration"
            )

        parent = parameters.robot_base_frame
        message = geometry_msgs.msg.TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = parent
        message.child_frame_id = parameters.tracking_base_frame
        message.transform = calibration.transform
        self.broadcaster.sendTransform(message)
        self.published = True
        self.timer.cancel()
        self.get_logger().info(f"Published {parent} -> {message.child_frame_id} from {self.name!r}")


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
    return 0
