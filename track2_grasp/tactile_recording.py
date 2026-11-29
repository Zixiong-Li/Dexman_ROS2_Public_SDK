"""读一个 DexH13 触觉模块，记录闭合和保持阶段的接触力。"""

import csv
import json
from math import hypot
from time import monotonic

from dexh13_hand.msg import Tactile
import rclpy


class TactileRecorder:
    def __init__(self, node, topic, sensor_index, threshold_n, timeout_s):
        self.node = node
        self.topic = topic
        self.sensor_index = sensor_index
        self.threshold_n = threshold_n
        self.timeout_s = timeout_s
        self.sensor_name = None
        self.last_sample_at = None
        self.last_force_n = None
        self.preclose_force_n = None
        self.trigger_force_n = None
        self.close_result = None
        self.phase = None
        self.samples = []
        self.started_at = monotonic()
        # 只留最新的消息，避免开始闭合时读到排队的旧数据。
        self.subscription = node.create_subscription(Tactile, topic, self.on_tactile, 1)

    def on_tactile(self, message):
        index = self.sensor_index
        if index >= min(len(message.x), len(message.y), len(message.z)):
            return

        x_n = message.x[index] / 10.0
        y_n = message.y[index] / 10.0
        z_n = message.z[index] / 10.0
        force_n = hypot(x_n, y_n, z_n)
        self.last_sample_at = monotonic()
        self.last_force_n = force_n
        if index < len(message.name):
            self.sensor_name = message.name[index]
        if self.phase is None:
            return

        stamp = message.header.stamp
        self.samples.append((
            self.phase, self.last_sample_at - self.started_at,
            stamp.sec * 1_000_000_000 + stamp.nanosec,
            x_n, y_n, z_n, force_n,
        ))
        if (
            self.phase == "closing" and self.threshold_n is not None
            and self.trigger_force_n is None and force_n >= self.threshold_n
        ):
            self.trigger_force_n = force_n

    def wait_for_sample(self, timeout_s=3.0):
        previous = self.last_sample_at
        deadline = monotonic() + timeout_s
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.last_sample_at != previous:
                return True
        return False

    def start_closing(self):
        self.started_at = monotonic()
        self.preclose_force_n = self.last_force_n
        self.phase = "closing"

    def stop_reason(self):
        """B 组在闭合期间调用，直到达到阈值或丢失触觉读数。"""
        if self.last_sample_at is None or monotonic() - self.last_sample_at >= self.timeout_s:
            return "tactile_timeout"
        if self.trigger_force_n is not None:
            return "tactile_threshold"
        return None

    def record_hold(self, duration_s):
        self.phase = "holding"
        samples_before = len(self.samples)
        deadline = monotonic() + duration_s
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=min(0.05, max(0.0, deadline - monotonic())))
        self.phase = None
        return (
            rclpy.ok()
            and 0 < samples_before < len(self.samples)
            and monotonic() - self.last_sample_at < self.timeout_s
        )

    def save(self, trial_dir, mode, config_path, lift_motion_completed):
        with (trial_dir / "tactile.csv").open("w", encoding="utf-8", newline="") as file:
            writer = csv.writer(file)
            writer.writerow((
                "phase", "elapsed_s", "sensor_stamp_ns",
                "force_x_n", "force_y_n", "force_z_n", "contact_force_n",
            ))
            writer.writerows(self.samples)

        peak = max((sample[-1] for sample in self.samples), default=None)
        summary = {
            "mode": mode,
            "config": str(config_path),
            "tactile_topic": self.topic,
            "sensor_index": self.sensor_index,
            "sensor_name": self.sensor_name,
            "preclose_force_n": self.preclose_force_n,
            "threshold_n": self.threshold_n,
            "trigger_force_n": self.trigger_force_n,
            "peak_contact_force_n": peak,
            "closing_samples": sum(sample[0] == "closing" for sample in self.samples),
            "holding_samples": sum(sample[0] == "holding" for sample in self.samples),
            "close_result": self.close_result,
            "lift_motion_completed": lift_motion_completed,
        }
        with (trial_dir / "summary.json").open("w", encoding="utf-8") as file:
            json.dump(summary, file, ensure_ascii=False, indent=2)
            file.write("\n")
        return peak
