#!/usr/bin/python3
"""Offline TUM trajectory evaluation. Ground truth is read only by this tool."""

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_tum(path):
    poses = []
    with Path(path).open(encoding="utf-8") as stream:
        for line in stream:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            values = [float(item) for item in line.split()]
            if len(values) != 8 or not np.all(np.isfinite(values)):
                continue
            poses.append((values[0], pose_matrix(values[1:4], values[4:8])))
    poses.sort(key=lambda item: item[0])
    return poses


def pose_matrix(translation, quaternion_xyzw):
    x, y, z, w = quaternion_xyzw
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm <= 0:
        raise ValueError("zero quaternion")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    rotation = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def rotation_to_quaternion(rotation):
    trace = np.trace(rotation)
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        w, x, y, z = 0.25*s, (rotation[2,1]-rotation[1,2])/s, (rotation[0,2]-rotation[2,0])/s, (rotation[1,0]-rotation[0,1])/s
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            s = math.sqrt(1 + rotation[0,0] - rotation[1,1] - rotation[2,2]) * 2
            w, x, y, z = (rotation[2,1]-rotation[1,2])/s, 0.25*s, (rotation[0,1]+rotation[1,0])/s, (rotation[0,2]+rotation[2,0])/s
        elif index == 1:
            s = math.sqrt(1 + rotation[1,1] - rotation[0,0] - rotation[2,2]) * 2
            w, x, y, z = (rotation[0,2]-rotation[2,0])/s, (rotation[0,1]+rotation[1,0])/s, 0.25*s, (rotation[1,2]+rotation[2,1])/s
        else:
            s = math.sqrt(1 + rotation[2,2] - rotation[0,0] - rotation[1,1]) * 2
            w, x, y, z = (rotation[1,0]-rotation[0,1])/s, (rotation[0,2]+rotation[2,0])/s, (rotation[1,2]+rotation[2,1])/s, 0.25*s
    quaternion = np.array([x, y, z, w])
    return quaternion / np.linalg.norm(quaternion)


def associate(first, second, max_difference=0.02):
    candidates = []
    for i, (first_time, _) in enumerate(first):
        for j, (second_time, _) in enumerate(second):
            difference = abs(first_time - second_time)
            if difference <= max_difference:
                candidates.append((difference, i, j))
    candidates.sort()
    used_first, used_second, pairs = set(), set(), []
    for difference, i, j in candidates:
        if i in used_first or j in used_second:
            continue
        used_first.add(i)
        used_second.add(j)
        pairs.append((i, j, difference))
    return sorted(pairs)


def rigid_alignment(source_xyz, target_xyz):
    """Return R,t mapping source to target, with scale fixed to exactly 1."""
    source_center = source_xyz.mean(axis=0)
    target_center = target_xyz.mean(axis=0)
    covariance = (source_xyz - source_center).T @ (target_xyz - target_center)
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    return rotation, translation


def statistics(values):
    values = np.asarray(values, dtype=float)
    if not values.size:
        return {key: None for key in ("rmse", "mean", "median", "p95", "max")}
    return {
        "rmse": float(np.sqrt(np.mean(values ** 2))),
        "mean": float(np.mean(values)),
        "median": float(np.median(values)),
        "p95": float(np.percentile(values, 95)),
        "max": float(np.max(values)),
    }


def path_length(poses):
    if len(poses) < 2:
        return 0.0
    xyz = np.asarray([pose[:3, 3] for pose in poses])
    return float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum())


def rotation_angle(rotation):
    cosine = np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0)
    return float(math.acos(cosine))


def evaluate(estimated, groundtruth, max_difference=0.02, rpe_delta=30):
    pairs = associate(estimated, groundtruth, max_difference)
    if len(pairs) < 3:
        raise ValueError("fewer than three associated trajectory poses")
    est = [estimated[i][1] for i, _, _ in pairs]
    gt = [groundtruth[j][1] for _, j, _ in pairs]
    timestamps = np.asarray([estimated[i][0] for i, _, _ in pairs])
    rotation, translation = rigid_alignment(
        np.asarray([pose[:3, 3] for pose in est]), np.asarray([pose[:3, 3] for pose in gt]))
    aligned = []
    for pose in est:
        transformed = np.eye(4)
        transformed[:3, :3] = rotation @ pose[:3, :3]
        transformed[:3, 3] = rotation @ pose[:3, 3] + translation
        aligned.append(transformed)
    ate = np.asarray([np.linalg.norm(a[:3, 3] - g[:3, 3]) for a, g in zip(aligned, gt)])
    rpe_translation, rpe_rotation = [], []
    for i in range(0, len(aligned) - rpe_delta):
        j = i + rpe_delta
        gt_relative = np.linalg.inv(gt[i]) @ gt[j]
        est_relative = np.linalg.inv(aligned[i]) @ aligned[j]
        error = np.linalg.inv(gt_relative) @ est_relative
        rpe_translation.append(np.linalg.norm(error[:3, 3]))
        rpe_rotation.append(rotation_angle(error[:3, :3]))
    gt_length, est_length = path_length(gt), path_length(aligned)
    return {
        "alignment": "SE3_no_scale",
        "alignment_scale": 1.0,
        "associated_pose_count": len(pairs),
        "max_timestamp_difference_seconds": float(max(item[2] for item in pairs)),
        "ate_translation_m": statistics(ate),
        "rpe_delta_frames": rpe_delta,
        "rpe_valid_pair_count": len(rpe_translation),
        "rpe_translation_m": statistics(rpe_translation),
        "rpe_rotation_deg": statistics(np.degrees(rpe_rotation)),
        "groundtruth_path_length_m": gt_length,
        "estimated_path_length_m": est_length,
        "path_length_ratio": est_length / gt_length if gt_length else None,
    }, {"timestamps": timestamps, "estimated": aligned, "groundtruth": gt,
        "ate": ate, "rpe_translation": np.asarray(rpe_translation),
        "rpe_rotation_deg": np.degrees(rpe_rotation)}


def write_tum(path, poses):
    with Path(path).open("w", encoding="utf-8") as stream:
        for timestamp, pose in poses:
            q = rotation_to_quaternion(pose[:3, :3])
            t = pose[:3, 3]
            stream.write(f"{timestamp:.9f} {t[0]:.9f} {t[1]:.9f} {t[2]:.9f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")


def read_metrics(path):
    if not path or not Path(path).is_file():
        return []
    with Path(path).open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def save_plots(output, sequence, arrays, metrics):
    plot_dir = output / "plots"
    plot_dir.mkdir(parents=True, exist_ok=True)
    est = np.asarray([pose[:3, 3] for pose in arrays["estimated"]])
    gt = np.asarray([pose[:3, 3] for pose in arrays["groundtruth"]])
    subtitle = f"{sequence} | TUM RGB-D | Offline evaluation | SE3 alignment"
    for axes, labels, filename in [((0, 1), ("X [m]", "Y [m]"), "trajectory_xy.png"),
                                    ((0, 2), ("X [m]", "Z [m]"), "trajectory_xz.png")]:
        fig, ax = plt.subplots(figsize=(7, 5))
        ax.plot(gt[:, axes[0]], gt[:, axes[1]], label="ground truth")
        ax.plot(est[:, axes[0]], est[:, axes[1]], label="estimated trajectory")
        ax.set(xlabel=labels[0], ylabel=labels[1], title=subtitle)
        ax.axis("equal"); ax.grid(True); ax.legend(); fig.tight_layout(); fig.savefig(plot_dir / filename); plt.close(fig)
    fig = plt.figure(figsize=(7, 6)); ax = fig.add_subplot(projection="3d")
    ax.plot(*gt.T, label="ground truth"); ax.plot(*est.T, label="estimated trajectory")
    ax.set_title(subtitle); ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]"); ax.set_zlabel("Z [m]"); ax.legend()
    fig.tight_layout(); fig.savefig(plot_dir / "trajectory_3d.png"); plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 4)); ax.plot(arrays["timestamps"] - arrays["timestamps"][0], arrays["ate"])
    ax.set(xlabel="Time [s]", ylabel="ATE translation [m]", title=subtitle); ax.grid(True)
    fig.tight_layout(); fig.savefig(plot_dir / "ate_over_time.png"); plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 4)); ax.hist(arrays["rpe_translation"], bins=30)
    ax.set(xlabel="RPE translation [m]", ylabel="Count", title=subtitle); fig.tight_layout(); fig.savefig(plot_dir / "rpe_distribution.png"); plt.close(fig)
    if metrics:
        frames = [int(row["frame_index"]) for row in metrics]
        inliers = [float(row["inlier_ratio"] or 0) for row in metrics]
        latency = [float(row["total_latency_ms"] or 0) for row in metrics]
        states = {"UNINITIALIZED": 0, "TRACKING": 1, "DEGRADED": 2, "LOST": 3}
        state_values = [states.get(row["tracking_state"], -1) for row in metrics]
        for values, ylabel, filename in [(inliers, "PnP inlier ratio", "inlier_ratio.png"),
                                          (latency, "Total latency [ms]", "latency.png")]:
            fig, ax = plt.subplots(figsize=(8, 4)); ax.plot(frames, values)
            ax.set(xlabel="Frame", ylabel=ylabel, title=subtitle); ax.grid(True); fig.tight_layout(); fig.savefig(plot_dir / filename); plt.close(fig)
        fig, ax = plt.subplots(figsize=(8, 3)); ax.step(frames, state_values, where="post")
        ax.set_yticks(list(states.values()), list(states.keys())); ax.set(xlabel="Frame", title=subtitle); ax.grid(True)
        fig.tight_layout(); fig.savefig(plot_dir / "tracking_state_timeline.png"); plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--estimated", required=True)
    parser.add_argument("--groundtruth", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--metrics")
    parser.add_argument("--sequence", required=True)
    parser.add_argument("--max-difference", type=float, default=0.02)
    parser.add_argument("--rpe-delta", type=int, default=30)
    parser.add_argument("--baseline-output", required=True)
    args = parser.parse_args()
    output = Path(args.output); output.mkdir(parents=True, exist_ok=True)
    baseline_output = Path(args.baseline_output); baseline_output.mkdir(parents=True, exist_ok=True)
    estimated, groundtruth = read_tum(args.estimated), read_tum(args.groundtruth)
    result, arrays = evaluate(estimated, groundtruth, args.max_difference, args.rpe_delta)
    result["sequence"] = args.sequence
    result["dataset_source"] = "TUM RGB-D public dataset"
    result["estimated_pose_count"] = len(estimated)
    baseline = [(timestamp, estimated[0][1].copy()) for timestamp, _ in estimated]
    write_tum(baseline_output / "no_motion_trajectory.txt", baseline)
    baseline_result, _ = evaluate(baseline, groundtruth, args.max_difference, args.rpe_delta)
    baseline_result["sequence"] = args.sequence
    result["no_motion_baseline"] = baseline_result
    result["vo_beats_no_motion_ate"] = result["ate_translation_m"]["rmse"] < baseline_result["ate_translation_m"]["rmse"]
    (output / "evaluation.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    ate = result["ate_translation_m"]; rpe_t = result["rpe_translation_m"]; rpe_r = result["rpe_rotation_deg"]
    report = f"""# {args.sequence} RGB-D VO evaluation

- Dataset: TUM RGB-D public dataset
- Alignment: rigid SE(3), scale fixed to 1.0
- Associated poses: {result['associated_pose_count']}
- ATE RMSE / median / p95: {ate['rmse']:.6f} / {ate['median']:.6f} / {ate['p95']:.6f} m
- RPE translation RMSE / median: {rpe_t['rmse']:.6f} / {rpe_t['median']:.6f} m, delta {args.rpe_delta} frames
- RPE rotation RMSE / median: {rpe_r['rmse']:.6f} / {rpe_r['median']:.6f} deg
- Path length GT / estimated / ratio: {result['groundtruth_path_length_m']:.6f} / {result['estimated_path_length_m']:.6f} / {result['path_length_ratio']:.6f}
- No-motion ATE RMSE: {baseline_result['ate_translation_m']['rmse']:.6f} m
- VO beats no-motion baseline: {result['vo_beats_no_motion_ate']}
"""
    (output / "evaluation.md").write_text(report, encoding="utf-8")
    save_plots(output, args.sequence, arrays, read_metrics(args.metrics))
    (baseline_output / "evaluation.json").write_text(json.dumps(baseline_result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
