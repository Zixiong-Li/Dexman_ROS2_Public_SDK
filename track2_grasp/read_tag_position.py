"""从 ROS 2 读一次标签的位置。"""

import argparse
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def read_tag_pose(tf_buffer, reference_frame, tag_frame):
    """返回标签的位置和朝向，并保留参考坐标系和时间。"""
    transform = tf_buffer.lookup_transform(reference_frame, tag_frame, Time())
    translation = transform.transform.translation

    tag_pose = PoseStamped()
    tag_pose.header = transform.header
    tag_pose.pose.position.x = translation.x
    tag_pose.pose.position.y = translation.y
    tag_pose.pose.position.z = translation.z
    tag_pose.pose.orientation = transform.transform.rotation
    return tag_pose


def wait_for_tag_pose(node, reference_frame, tag_frame, timeout_s=5.0):
    """等待标签数据，成功时返回位姿，超时返回 None。"""
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, node)
    try:
        deadline = monotonic() + timeout_s
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                return read_tag_pose(tf_buffer, reference_frame, tag_frame)
            except TransformException:
                continue  # 刚启动时可能还没收到，先等下一次。
        return None
    finally:
        listener.unregister()


def main():
    parser = argparse.ArgumentParser(description="读取标签相对于指定坐标系的位置。")
    parser.add_argument("reference_frame", help="参考坐标系，例如相机或左臂底座")
    parser.add_argument("tag_frame", help="标签的坐标系名称")
    args = parser.parse_args()

    rclpy.init(args=[])
    node = rclpy.create_node("read_tag_position")
    try:
        tag_pose = wait_for_tag_pose(node, args.reference_frame, args.tag_frame)
        if tag_pose is None:
            print(f"5 秒内没读到 {args.tag_frame} 相对于 {args.reference_frame} 的位置。")
            return 1

        position = tag_pose.pose.position
        print(f"x={position.x:.3f}, y={position.y:.3f}, z={position.z:.3f} m")
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
