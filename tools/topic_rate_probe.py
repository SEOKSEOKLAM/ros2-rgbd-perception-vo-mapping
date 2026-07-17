#!/usr/bin/env python3
"""Measure subscriber-observed topic rates and serialized message sizes."""

import argparse
import csv
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rgbd_perception_msgs.msg import Obstacle3DArray
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


TOPICS = [
    ("/camera/color/image_raw", Image, qos_profile_sensor_data),
    ("/camera/depth/image_raw", Image, qos_profile_sensor_data),
    ("/camera/camera_info", CameraInfo, qos_profile_sensor_data),
    ("/points_raw", PointCloud2, qos_profile_sensor_data),
    ("/points_filtered", PointCloud2, qos_profile_sensor_data),
    ("/obstacles", Obstacle3DArray, 10),
    ("/local_costmap", OccupancyGrid, 10),
]


class Probe(Node):
    def __init__(self):
        super().__init__("topic_rate_probe")
        self.samples = {topic: [] for topic, _, _ in TOPICS}
        self.topic_subscriptions = []
        for topic, message_type, qos in TOPICS:
            self.topic_subscriptions.append(self.create_subscription(
                message_type, topic,
                lambda message, name=topic: self.callback(name, message), qos))

    def callback(self, topic, message):
        self.samples[topic].append(
            (time.monotonic_ns(), len(serialize_message(message))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    rclpy.init()
    node = Probe()
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        with open(args.output, "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow([
                "topic", "observed_messages", "observed_rate_hz",
                "serialized_size_bytes_mean", "expected_messages_15s",
            ])
            for topic, _, _ in TOPICS:
                samples = node.samples[topic]
                if len(samples) > 1:
                    span = (samples[-1][0] - samples[0][0]) / 1e9
                    rate = (len(samples) - 1) / span
                else:
                    rate = 0.0
                mean_size = (
                    sum(item[1] for item in samples) / len(samples)
                    if samples else 0.0)
                writer.writerow([
                    topic, len(samples), f"{rate:.6f}", f"{mean_size:.1f}",
                    f"{rate * 15.0:.1f}",
                ])
                print(topic, len(samples), f"{rate:.3f} Hz", f"{mean_size:.0f} B")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
