#!/usr/bin/env python3
"""Collect per-cluster geometry from the running C++ pipeline for diagnosis only."""

import argparse
import csv
import math
import pathlib
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rgbd_perception_msgs.msg import Obstacle3DArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


def stamp_key(header):
    return header.stamp.sec, header.stamp.nanosec


def center(obstacle):
    return np.array([
        obstacle.centroid.x, obstacle.centroid.y, obstacle.centroid.z], dtype=float)


class DiagnosticCollector(Node):
    def __init__(self, scene, output, frames):
        super().__init__("cluster_diagnostic_collector")
        self.scene = scene
        self.output = pathlib.Path(output)
        self.target_frames = frames
        self.clouds = {}
        self.detections = {}
        self.truth = {}
        self.rows = []
        self.completed = set()
        self.create_subscription(
            PointCloud2, "/obstacle_clouds", self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Obstacle3DArray, "/obstacles", self.on_detection, 10)
        self.create_subscription(Obstacle3DArray, "/ground_truth/obstacles", self.on_truth, 10)

    def on_cloud(self, message):
        self.clouds[stamp_key(message.header)] = message
        self.try_process(stamp_key(message.header))

    def on_detection(self, message):
        self.detections[stamp_key(message.header)] = message
        self.try_process(stamp_key(message.header))

    def on_truth(self, message):
        self.truth[stamp_key(message.header)] = message
        self.try_process(stamp_key(message.header))

    def try_process(self, key):
        if key in self.completed or not all(
                key in collection for collection in
                (self.clouds, self.detections, self.truth)):
            return
        cloud_array = point_cloud2.read_points_numpy(
            self.clouds[key], field_names=["x", "y", "z"], skip_nans=True)
        points = np.asarray(cloud_array)
        if points.dtype.fields:
            points = np.column_stack([points[name] for name in ("x", "y", "z")])
        points = points.reshape(-1, 3).astype(float, copy=False)
        detections = list(self.detections[key].obstacles)
        truths = list(self.truth[key].obstacles)
        centers = [center(item) for item in detections]
        unused_truth = set(range(len(truths)))
        matches = {}
        for detection_index, detection_center in enumerate(centers):
            if not unused_truth:
                break
            truth_index = min(
                unused_truth, key=lambda index: np.linalg.norm(
                    detection_center - center(truths[index])))
            distance = float(np.linalg.norm(detection_center - center(truths[truth_index])))
            if distance <= 0.30:
                matches[detection_index] = (truth_index, distance)
                unused_truth.remove(truth_index)

        for index, obstacle in enumerate(detections):
            c = centers[index]
            size = np.array([obstacle.size.x, obstacle.size.y, obstacle.size.z])
            minimum = c - size * 0.5
            maximum = c + size * 0.5
            epsilon = 1e-5
            inside = np.all((points >= minimum - epsilon) & (points <= maximum + epsilon), axis=1)
            cluster_points = points[inside]
            point_count = int(cluster_points.shape[0])
            plane_residual_ratio = (
                float(np.mean(np.abs(cluster_points[:, 2] - 3.0) <= 0.08))
                if point_count else 0.0)
            nearest_cluster = min(
                (float(np.linalg.norm(c - other)) for other_index, other in enumerate(centers)
                 if other_index != index), default=math.nan)
            nearest_truth = min(
                (float(np.linalg.norm(c - center(truth))) for truth in truths),
                default=math.nan)
            matched = index in matches
            if matched:
                classification = "true_obstacle"
                reason = "matched_within_0.30m"
                truth_id = matches[index][0]
                match_distance = matches[index][1]
            else:
                truth_id = -1
                match_distance = nearest_truth
                if plane_residual_ratio >= 0.80:
                    classification = "plane_residual"
                    reason = "near_background_plane_and_gt_distance_over_gate"
                elif point_count < 50 or np.max(size) < 0.08:
                    classification = "random_noise"
                    reason = "small_sparse_cluster_and_gt_distance_over_gate"
                elif math.isfinite(nearest_cluster) and nearest_cluster < 0.15:
                    classification = "object_fragment"
                    reason = "close_to_another_cluster_and_gt_distance_over_gate"
                elif size[2] > 0.08:
                    classification = "depth_discontinuity_edge"
                    reason = "large_depth_extent_and_gt_distance_over_gate"
                else:
                    classification = "other"
                    reason = "gt_distance_over_0.30m"
            self.rows.append({
                "scene": self.scene, "frame_sec": key[0], "frame_nanosec": key[1],
                "cluster_id": obstacle.id, "point_count": point_count,
                "centroid_x": round(c[0], 6), "centroid_y": round(c[1], 6),
                "centroid_z": round(c[2], 6), "aabb_width_x": round(size[0], 6),
                "aabb_height_y": round(size[1], 6), "aabb_depth_z": round(size[2], 6),
                "camera_distance": round(float(np.linalg.norm(c)), 6),
                "min_height_y": round(minimum[1], 6), "max_height_y": round(maximum[1], 6),
                "nearest_cluster_distance": (
                    round(nearest_cluster, 6) if math.isfinite(nearest_cluster) else "N/A"),
                "matched_ground_truth": matched, "ground_truth_id": truth_id,
                "ground_truth_distance": round(match_distance, 6),
                "plane_residual_ratio": round(plane_residual_ratio, 4),
                "classification": classification, "unmatched_reason": reason,
            })
        self.completed.add(key)

    def finished(self):
        return len(self.completed) >= self.target_frames

    def write(self):
        self.output.parent.mkdir(parents=True, exist_ok=True)
        if not self.rows:
            raise RuntimeError("no synchronized diagnostic frames collected")
        with self.output.open("w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(self.rows[0]))
            writer.writeheader()
            writer.writerows(self.rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--frames", type=int, default=1)
    arguments = parser.parse_args()
    rclpy.init()
    node = DiagnosticCollector(arguments.scene, arguments.output, arguments.frames)
    deadline = time.monotonic() + 30.0
    while rclpy.ok() and not node.finished() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    try:
        node.write()
    except RuntimeError as error:
        print(f"FAIL: {error}")
        status = 2
    else:
        print(f"frames={len(node.completed)} rows={len(node.rows)} output={node.output}")
        status = 0
    node.destroy_node()
    rclpy.shutdown()
    return status


if __name__ == "__main__":
    raise SystemExit(main())
