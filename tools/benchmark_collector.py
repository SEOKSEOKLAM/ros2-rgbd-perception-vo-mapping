#!/usr/bin/env python3
"""Collect frame-correlated ROS 2 benchmark metrics without implementing perception."""

import argparse
import csv
import math
import os
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rgbd_perception_msgs.msg import Obstacle3DArray, StageMetrics
from sensor_msgs.msg import Image


def key(header):
    return header.stamp.sec, header.stamp.nanosec


def stamp_seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def percentile(values, fraction):
    if not values:
        return math.nan
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    return ordered[lower] * (upper - position) + ordered[upper] * (position - lower)


def rate(values):
    return ((len(values) - 1) / (values[-1] - values[0])
            if len(values) > 1 and values[-1] > values[0] else math.nan)


class Collector(Node):
    def __init__(self, warmup, measured):
        super().__init__("benchmark_collector")
        self.target = warmup + measured
        self.depth_receipts = {}
        self.source_stamps = []
        self.output_samples = []
        self.truth = {}
        self.stage_metrics = {}
        self.callback_cpu_ms = []
        self.create_subscription(
            Image, "/camera/depth/image_raw", self.on_depth, qos_profile_sensor_data)
        self.create_subscription(
            Obstacle3DArray, "/ground_truth/obstacles", self.on_truth, 1000)
        self.create_subscription(Obstacle3DArray, "/obstacles", self.on_obstacles, 1000)
        self.create_subscription(StageMetrics, "/metrics/stages", self.on_stage, 1000)

    def on_depth(self, message):
        start = time.perf_counter()
        frame_key = key(message.header)
        self.depth_receipts[frame_key] = time.perf_counter()
        self.source_stamps.append(stamp_seconds(message.header))
        self.callback_cpu_ms.append((time.perf_counter() - start) * 1000.0)

    def on_truth(self, message):
        start = time.perf_counter()
        self.truth[key(message.header)] = message
        self.callback_cpu_ms.append((time.perf_counter() - start) * 1000.0)

    def on_obstacles(self, message):
        start = time.perf_counter()
        self.output_samples.append((key(message.header), time.perf_counter(), message))
        self.callback_cpu_ms.append((time.perf_counter() - start) * 1000.0)

    def on_stage(self, message):
        start = time.perf_counter()
        self.stage_metrics.setdefault(key(message.header), {})[message.stage] = message
        self.callback_cpu_ms.append((time.perf_counter() - start) * 1000.0)


def summarize(arguments, node):
    measured_samples = node.output_samples[arguments.warmup:arguments.warmup + arguments.frames]
    if len(measured_samples) < arguments.frames:
        raise RuntimeError(
            f"received {len(measured_samples)}/{arguments.frames} measured output frames")
    measured_keys = [sample[0] for sample in measured_samples]
    measured_header_stamps = [sample[0][0] + sample[0][1] * 1e-9 for sample in measured_samples]
    output_receipts = [sample[1] for sample in measured_samples]
    start_stamp, end_stamp = measured_header_stamps[0], measured_header_stamps[-1]
    source_stamps = [
        value for value in node.source_stamps if start_stamp <= value <= end_stamp]

    stage_values = {name: [] for name in (
        "projection", "filtering", "segmentation", "clustering")}
    raw_points = []
    filtered_points = []
    non_plane_points = []
    for frame_key in measured_keys:
        metrics = node.stage_metrics.get(frame_key, {})
        for stage in stage_values:
            if stage in metrics:
                stage_values[stage].append(metrics[stage].latency_ms)
        if "projection" in metrics:
            raw_points.append(metrics["projection"].output_points)
        if "filtering" in metrics:
            filtered_points.append(metrics["filtering"].output_points)
        if "segmentation" in metrics:
            non_plane_points.append(metrics["segmentation"].output_points)

    missing = {
        stage: arguments.frames - len(values)
        for stage, values in stage_values.items() if len(values) < arguments.frames}
    if missing:
        raise RuntimeError(f"missing frame-correlated stage metrics: {missing}")

    end_to_end = []
    detected_counts = []
    truth_counts = []
    squared_errors = []
    true_positives = 0
    total_detections = 0
    total_truth = 0
    for frame_key, receipt, detections_message in measured_samples:
        if frame_key in node.depth_receipts:
            end_to_end.append((receipt - node.depth_receipts[frame_key]) * 1000.0)
        truth_message = node.truth.get(frame_key)
        if truth_message is None:
            continue
        detections = list(detections_message.obstacles)
        truths = list(truth_message.obstacles)
        detected_counts.append(len(detections))
        truth_counts.append(len(truths))
        total_detections += len(detections)
        total_truth += len(truths)
        unused = list(truths)
        for detection in detections:
            if not unused:
                break
            truth = min(unused, key=lambda item:
                (item.centroid.x - detection.centroid.x) ** 2 +
                (item.centroid.y - detection.centroid.y) ** 2 +
                (item.centroid.z - detection.centroid.z) ** 2)
            distance = math.dist(
                (detection.centroid.x, detection.centroid.y, detection.centroid.z),
                (truth.centroid.x, truth.centroid.y, truth.centroid.z))
            if distance <= arguments.match_distance:
                true_positives += 1
                squared_errors.append(distance * distance)
                unused.remove(truth)

    if len(end_to_end) < arguments.frames:
        raise RuntimeError(
            f"missing end-to-end pairs: {len(end_to_end)}/{arguments.frames}")

    row = {
        "scene": arguments.scene,
        "warmup_frame_count": arguments.warmup,
        "measured_frame_count": arguments.frames,
        "source_publish_rate_hz": rate(source_stamps),
        "output_rate_hz": rate(output_receipts),
        "output_source_span_rate_hz": rate(measured_header_stamps),
    }
    for stage, values in stage_values.items():
        row[f"{stage}_mean_ms"] = statistics.mean(values)
        row[f"{stage}_p50_ms"] = percentile(values, 0.50)
        row[f"{stage}_p95_ms"] = percentile(values, 0.95)
    row.update({
        "end_to_end_mean_ms": statistics.mean(end_to_end),
        "end_to_end_p50_ms": percentile(end_to_end, 0.50),
        "end_to_end_p95_ms": percentile(end_to_end, 0.95),
        "processing_throughput_estimate_hz": 1000.0 / sum(
            statistics.mean(values) for values in stage_values.values()),
        "raw_point_count_mean": statistics.mean(raw_points),
        "filtered_point_count_mean": statistics.mean(filtered_points),
        "non_plane_point_count_mean": statistics.mean(non_plane_points),
        "point_reduction_ratio": 1.0 - statistics.mean(filtered_points) /
        statistics.mean(raw_points),
        "ground_truth_obstacle_count": round(statistics.mean(truth_counts)),
        "detected_obstacle_count": round(statistics.mean(detected_counts)),
        "precision": true_positives / total_detections if total_detections else 0.0,
        "recall": true_positives / total_truth if total_truth else 0.0,
        "centroid_rmse_m": math.sqrt(statistics.mean(squared_errors))
        if squared_errors else math.nan,
        "match_distance_m": arguments.match_distance,
        "collector_callback_cpu_mean_ms": statistics.mean(node.callback_cpu_ms),
        "collector_callback_cpu_p95_ms": percentile(node.callback_cpu_ms, 0.95),
    })
    return {name: round(value, 6) if isinstance(value, float) and math.isfinite(value)
            else value for name, value in row.items()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", required=True)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--frames", type=int, default=100)
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--match-distance", type=float, default=0.35)
    parser.add_argument("--output", required=True)
    arguments = parser.parse_args()
    if arguments.warmup < 0 or arguments.frames <= 0 or arguments.match_distance <= 0:
        parser.error("warmup, frames, and match distance are out of range")
    rclpy.init()
    node = Collector(arguments.warmup, arguments.frames)
    deadline = time.monotonic() + arguments.timeout
    while rclpy.ok() and len(node.output_samples) < node.target and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    drain_deadline = time.monotonic() + 2.0
    while rclpy.ok() and time.monotonic() < drain_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    try:
        row = summarize(arguments, node)
    except RuntimeError as error:
        print(f"FAIL: {error}")
        status = 2
    else:
        exists = os.path.exists(arguments.output)
        with open(arguments.output, "a", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(row))
            if not exists:
                writer.writeheader()
            writer.writerow(row)
        print(row)
        status = 0
    node.destroy_node()
    rclpy.shutdown()
    return status


if __name__ == "__main__":
    raise SystemExit(main())
