#!/usr/bin/env python3
"""Bounded integration assertions; no perception algorithm is implemented here."""

import json
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rgbd_perception_msgs.msg import Obstacle3DArray
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


class RuntimeValidator(Node):
    def __init__(self):
        super().__init__("rgbd_runtime_validator")
        self.messages = {}
        sensor_topics = {
            "rgb": (Image, "/camera/color/image_raw"),
            "depth": (Image, "/camera/depth/image_raw"),
            "camera_info": (CameraInfo, "/camera/camera_info"),
            "raw": (PointCloud2, "/points_raw"),
            "filtered": (PointCloud2, "/points_filtered"),
            "non_plane": (PointCloud2, "/points_non_plane"),
        }
        for key, (message_type, topic) in sensor_topics.items():
            self.create_subscription(
                message_type, topic, lambda message, k=key: self.messages.__setitem__(k, message),
                qos_profile_sensor_data)
        self.create_subscription(
            Obstacle3DArray, "/ground_truth/obstacles",
            lambda message: self.messages.__setitem__("ground_truth", message), 10)
        self.create_subscription(
            Obstacle3DArray, "/obstacles",
            lambda message: self.messages.__setitem__("obstacles", message), 10)
        self.create_subscription(
            OccupancyGrid, "/local_costmap",
            lambda message: self.messages.__setitem__("costmap", message), 10)


def point_count(message):
    return message.width * message.height


def main():
    rclpy.init()
    node = RuntimeValidator()
    required = {
        "rgb", "depth", "camera_info", "ground_truth", "raw", "filtered",
        "non_plane", "obstacles", "costmap"}
    deadline = time.monotonic() + 20.0
    while rclpy.ok() and not required.issubset(node.messages) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)

    errors = []
    missing = sorted(required.difference(node.messages))
    if missing:
        errors.append("missing messages: " + ", ".join(missing))
    if not errors:
        messages = node.messages
        frames = {messages[key].header.frame_id for key in required}
        if frames != {"camera_link"}:
            errors.append(f"inconsistent frame_id values: {sorted(frames)}")
        for key in required:
            stamp = messages[key].header.stamp
            if stamp.sec == 0 and stamp.nanosec == 0:
                errors.append(f"zero timestamp: {key}")
        if messages["rgb"].width != messages["depth"].width or messages["rgb"].height != messages["depth"].height:
            errors.append("RGB/depth dimensions differ")
        if messages["camera_info"].width != messages["rgb"].width:
            errors.append("CameraInfo/image width differs")
        raw = point_count(messages["raw"])
        filtered = point_count(messages["filtered"])
        non_plane = point_count(messages["non_plane"])
        if raw <= 0:
            errors.append("raw point cloud is empty")
        if not 0 < filtered < raw:
            errors.append(f"unexpected filtered count: raw={raw}, filtered={filtered}")
        if not 0 < non_plane < filtered:
            errors.append(f"unexpected non-plane count: filtered={filtered}, non_plane={non_plane}")
        if not messages["ground_truth"].obstacles:
            errors.append("ground truth obstacle array is empty")
        if not messages["obstacles"].obstacles:
            errors.append("detected obstacle array is empty")
        occupied = sum(value == 100 for value in messages["costmap"].data)
        if occupied == 0:
            errors.append("occupancy grid has no occupied cells")
        summary = {
            "frame_id": next(iter(frames)), "raw_points": raw,
            "filtered_points": filtered, "non_plane_points": non_plane,
            "ground_truth_obstacles": len(messages["ground_truth"].obstacles),
            "detected_obstacles": len(messages["obstacles"].obstacles),
            "occupied_cells": occupied,
        }
        print(json.dumps(summary, sort_keys=True))
    for error in errors:
        print("FAIL:", error)
    node.destroy_node()
    rclpy.shutdown()
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
