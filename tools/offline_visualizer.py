#!/usr/bin/env python3
"""Capture one synchronized perception result and render non-RViz evidence."""

import argparse
from pathlib import Path
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rgbd_perception_msgs.msg import Obstacle3DArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


def stamp_key(message):
    stamp = message.header.stamp
    return stamp.sec, stamp.nanosec


def xyz_array(message):
    points = point_cloud2.read_points(
        message, field_names=("x", "y", "z"), skip_nans=True)
    if points.dtype.names:
        return np.column_stack([points[name] for name in ("x", "y", "z")])
    return np.asarray(points, dtype=np.float32).reshape((-1, 3))


class CaptureNode(Node):
    def __init__(self):
        super().__init__("offline_visualizer")
        self.frames = {}
        self.result = None
        self.create_subscription(
            PointCloud2, "/points_filtered", self.filtered_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, "/points_non_plane", self.non_plane_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            Obstacle3DArray, "/obstacles", self.obstacles_callback, 10)
        self.create_subscription(
            OccupancyGrid, "/local_costmap", self.grid_callback, 10)

    def update(self, message, field, value):
        key = stamp_key(message)
        frame = self.frames.setdefault(key, {})
        frame[field] = value
        if {"filtered", "non_plane", "obstacles", "grid"} <= frame.keys():
            self.result = key, frame
        if len(self.frames) > 20:
            for old_key in sorted(self.frames)[:-10]:
                del self.frames[old_key]

    def filtered_callback(self, message):
        self.update(message, "filtered", xyz_array(message))

    def non_plane_callback(self, message):
        self.update(message, "non_plane", xyz_array(message))

    def obstacles_callback(self, message):
        self.update(message, "obstacles", message)

    def grid_callback(self, message):
        self.update(message, "grid", message)


def sample(points, limit=20000):
    if len(points) <= limit:
        return points
    return points[::max(1, len(points) // limit)][:limit]


def save_cloud(points, path, label, color):
    points = sample(points)
    figure = plt.figure(figsize=(8, 6), constrained_layout=True)
    axes = figure.add_subplot(111, projection="3d")
    axes.scatter(points[:, 0], points[:, 1], points[:, 2], s=0.6, c=color)
    axes.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]")
    axes.set_title(f"Offline visualization — {label}")
    figure.savefig(path, dpi=160)
    plt.close(figure)


def box_edges(center, size):
    lower = center - size / 2.0
    upper = center + size / 2.0
    corners = np.array([
        [x, y, z]
        for x in (lower[0], upper[0])
        for y in (lower[1], upper[1])
        for z in (lower[2], upper[2])
    ])
    for i in range(8):
        for axis in range(3):
            j = i ^ (1 << (2 - axis))
            if i < j:
                yield corners[[i, j]]


def save_aabbs(points, obstacles, path):
    points = sample(points, 12000)
    figure = plt.figure(figsize=(8, 6), constrained_layout=True)
    axes = figure.add_subplot(111, projection="3d")
    axes.scatter(points[:, 0], points[:, 1], points[:, 2], s=0.8, c="#777777")
    for obstacle in obstacles.obstacles:
        center = np.array([
            obstacle.centroid.x, obstacle.centroid.y, obstacle.centroid.z])
        size = np.array([obstacle.size.x, obstacle.size.y, obstacle.size.z])
        for edge in box_edges(center, size):
            axes.plot(edge[:, 0], edge[:, 1], edge[:, 2], c="#d62728", lw=2)
        axes.text(*center, f"ID {obstacle.id}", color="#d62728")
    axes.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]")
    axes.set_title("Offline visualization — detected obstacle AABBs")
    figure.savefig(path, dpi=160)
    plt.close(figure)


def save_costmap(message, path):
    data = np.asarray(message.data, dtype=np.int16).reshape(
        (message.info.height, message.info.width))
    x0 = message.info.origin.position.x
    y0 = message.info.origin.position.y
    resolution = message.info.resolution
    extent = [
        x0, x0 + message.info.width * resolution,
        y0, y0 + message.info.height * resolution,
    ]
    figure, axes = plt.subplots(figsize=(7, 6), constrained_layout=True)
    image = axes.imshow(
        data, origin="lower", extent=extent, cmap="gray_r", vmin=-1, vmax=100)
    axes.set(xlabel="x [m]", ylabel="y [m]")
    axes.set_title("Offline visualization — local occupancy costmap")
    figure.colorbar(image, ax=axes, label="occupancy [0–100]")
    figure.savefig(path, dpi=160)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = CaptureNode()
    deadline = time.monotonic() + args.timeout
    try:
        while node.result is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
        if node.result is None:
            raise RuntimeError("timed out waiting for synchronized pipeline topics")
        key, frame = node.result
        save_cloud(frame["filtered"], output / "filtered_cloud.png",
                   "filtered cloud", "#1f77b4")
        save_cloud(frame["non_plane"], output / "non_plane_cloud.png",
                   "non-plane cloud", "#ff7f0e")
        save_aabbs(frame["non_plane"], frame["obstacles"],
                   output / "obstacle_aabbs.png")
        save_costmap(frame["grid"], output / "local_costmap.png")
        print(
            f"captured_stamp={key[0]}.{key[1]:09d} "
            f"filtered_points={len(frame['filtered'])} "
            f"non_plane_points={len(frame['non_plane'])} "
            f"obstacles={len(frame['obstacles'].obstacles)}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
