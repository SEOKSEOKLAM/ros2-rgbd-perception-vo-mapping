# ROS2 RGB-D Perception, Visual Odometry and 3D Mapping

A C++17 and ROS2 RGB-D robotics pipeline covering point-cloud perception, ORB-PnP visual odometry, and VO-guided incremental colored 3D mapping.

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![CI](https://github.com/SEOKSEOKLAM/ros2-rgbd-perception-vo-mapping/actions/workflows/ci.yml/badge.svg)](https://github.com/SEOKSEOKLAM/ros2-rgbd-perception-vo-mapping/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)

## Results at a glance

| Module | Public evaluation | Accepted result |
|---|---|---:|
| RGB-D Perception | 4 deterministic synthetic scenarios | Precision / Recall **1.000 / 1.000** |
| Visual Odometry | TUM fr1/xyz | ATE RMSE **0.061 m**, 100% associated-frame coverage |
| Visual Odometry | TUM fr1/desk held-out | ATE RMSE **0.091 m**, 100% associated-frame coverage |
| VO-Guided Mapping | TUM fr1/xyz | F-score@0.10 m **0.914**, symmetric p95 **0.117 m** |
| VO-Guided Mapping | TUM fr1/desk held-out | F-score@0.10 m **0.856**, symmetric p95 **0.138 m** |
| Engineering | Dataset-free workspace tests | **75 tests, 0 failures** |

VO and map results use the public [TUM RGB-D dataset](https://cvg.cit.tum.de/data/datasets/rgbd-dataset). Evaluation uses fixed-scale SE(3) trajectory alignment. Ground truth is used only for post-hoc evaluation. Mapping is VO-guided sequential fusion, **not full SLAM**.

## Architecture

```mermaid
graph TD
    A["RGB-D images and camera intrinsics"] --> B["Camera model and depth projection"]
    B --> C["Point-cloud perception"]
    A --> D["ORB + Depth + PnP-RANSAC VO"]
    B --> E["Keyframe point cloud"]
    D --> E
    E --> F["Incremental voxel-hash mapping"]
    C --> G["ROS 2 perception outputs"]
    D --> H["Odometry, Path and TF"]
    F --> I["Global PointCloud2 and PCD/PLY"]
    D --> K["Offline SE(3) evaluation"]
    F --> K
    J["TUM ground truth (evaluation only)"] -.-> K
```

The perception, VO, and mapping paths remain separate. Ground truth never enters pose estimation, keyframe selection, or map fusion.

## Live synthetic perception demo

![Live synthetic RGB-D perception in RViz2](docs/images/portfolio/rviz_synthetic_perception.png)

*Live ROS 2 visualization of a deterministic synthetic RGB-D scene; not real-camera evidence.*

- Filtered RGB point cloud after depth projection and geometric filtering.
- RANSAC-removed non-plane obstacle points highlighted in red.
- Euclidean clusters with AABB markers; IDs are per-frame cluster labels, not persistent tracking IDs.

## VO trajectory evidence

| TUM fr1/xyz — development sequence | TUM fr1/desk — held-out sequence with frozen parameters |
|---|---|
| ![fr1 xyz estimated and ground-truth XY trajectories](docs/images/portfolio/vo_trajectory_fr1_xyz.png) | ![fr1 desk estimated and ground-truth XY trajectories](docs/images/portfolio/vo_trajectory_fr1_desk.png) |
| ATE RMSE **0.061 m**; 100% associated-frame coverage. | ATE RMSE **0.091 m**; 100% associated-frame coverage. |

Both plots use fixed-scale SE(3) alignment. TUM ground truth is used post-hoc for evaluation only and never enters pose estimation or frame recovery.

## VO-guided mapping visualization

| TUM fr1/xyz accepted map | TUM fr1/desk accepted held-out map |
|---|---|
| ![fr1 xyz accepted estimated map](docs/images/portfolio/mapping_fr1_xyz.png) | ![fr1 desk accepted estimated map](docs/images/portfolio/mapping_fr1_desk.png) |
| 76 keyframes; 11,167 map points. | 93 keyframes; 20,222 map points. |

| Metric | fr1/xyz | fr1/desk held-out |
|---|---:|---:|
| F-score@0.10 m | **0.914** | **0.856** |
| Symmetric p95 | **0.117 m** | **0.138 m** |

**VO-guided incremental mapping, not full SLAM.** These are accepted-map visualizations of sequential VO-only fusion, with no loop closure, pose graph, global optimization, bundle adjustment, map ICP, or ground-truth correction.

## Accepted quantitative evidence

| | |
|---|---|
| ![Perception metrics](docs/images/portfolio/perception_metrics.png) | ![VO ATE](docs/images/portfolio/vo_ate.png) |
| Accepted deterministic synthetic perception metrics. | Accepted TUM trajectory ATE summary; lower is better. |
| ![Mapping F-score](docs/images/portfolio/mapping_fscore.png) | ![Mapping p95](docs/images/portfolio/mapping_p95.png) |
| Estimated VO maps versus no-motion baselines. | Post-hoc oracle-reference symmetric p95 distances. |
| ![Synthetic calibration preview](docs/images/portfolio/calibration_preview.png) | |
| Existing synthetic chessboard calibration preview; not real-camera evidence. | |

Charts are deterministic renderings of accepted values in [`docs/portfolio_metrics.json`](docs/portfolio_metrics.json), not new experiments. The final image is a synthetic calibration preview, not real-camera calibration evidence. Full local acceptance artifacts, datasets, bags, and point clouds are intentionally excluded from this public repository.

## Modules

- **Perception:** RGB-D back-projection, PassThrough/VoxelGrid/outlier filtering, RANSAC plane removal, Euclidean clustering, visible-point AABBs, markers, and local occupancy grid.
- **Visual Odometry:** ORB, depth-supported 3D correspondences, Hamming matching, PnP-RANSAC/LM, motion validation, `T_world_camera` accumulation, Odometry/Path/TF.
- **Mapping:** VO-only keyframes, bounded incremental colored voxel hash, deterministic ASCII PCD/PLY, PointCloud2 publishing, and atomic map save service.

The transform convention is `T_a_b`: points in frame `b` are transformed into frame `a`. VO accumulates `T_world_current = T_world_previous × inverse(T_current_previous)`, and mapping uses `p_world = T_world_camera × p_camera`.

### Repository layout

```text
src/       10 ROS2 packages: perception, VO, mapping
scripts/   build, demo, benchmark, and opt-in dataset download helpers
tests/     synthetic ROS2 integration smoke test
tools/     evaluation and reporting utilities
docs/      algorithms, accepted public results, reproducibility, claim boundaries
data/      small synthetic calibration assets only; TUM data is ignored
```

## Quick start

### A. Build and dataset-free tests

Tested on Ubuntu 24.04, ROS 2 Jazzy, GCC 13, OpenCV 4.6, PCL 1.14, and Eigen 3.4.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test
colcon test-result --verbose
```

### B. Synthetic perception demo

No camera or dataset is required:

```bash
# Headless synthetic pipeline:
./scripts/run_synthetic_demo.sh multi_obstacle

# The same pipeline with the dedicated RViz configuration:
RVIZ=true ./scripts/run_synthetic_demo.sh multi_obstacle
```

The direct launch entry point is:

```bash
conda deactivate  # Repeat until no Conda environment is active.
test "$(command -v python3)" = /usr/bin/python3
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rgbd_perception_bringup synthetic_perception_rviz.launch.py
```

Use system Python 3.12. The FPS shown in RViz is rendering FPS, not algorithm throughput or end-to-end ROS system FPS. The dedicated configuration intentionally excludes the Map display because of a known VMware llvmpipe GLSL issue.

### C. TUM VO and mapping

The dataset is not bundled. Review the license and download instructions first:

```bash
./scripts/download_tum_rgbd.sh --help
./scripts/download_tum_rgbd.sh --dry-run
./scripts/download_tum_rgbd.sh --yes
```

Expected directories are `data/tum_rgbd/rgbd_dataset_freiburg1_xyz` and `data/tum_rgbd/rgbd_dataset_freiburg1_desk`. Run VO first, then mapping:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run rgbd_vo_core tum_rgbd_vo_runner \
  --dataset data/tum_rgbd/rgbd_dataset_freiburg1_xyz \
  --config src/rgbd_vo_bringup/config/vo.yaml \
  --output output/vo/fr1_xyz

ros2 run rgbd_mapping_core tum_mapping_runner \
  --mode estimated \
  --dataset data/tum_rgbd/rgbd_dataset_freiburg1_xyz \
  --trajectory output/vo/fr1_xyz/estimated_trajectory.txt \
  --vo-metrics output/vo/fr1_xyz/frame_metrics.csv \
  --config src/rgbd_mapping_bringup/config/offline_mapping.yaml \
  --output output/mapping/fr1_xyz
```

`output/` is a local working directory; generated maps must not be committed. Detailed evaluation steps are in [`docs/reproducibility.md`](docs/reproducibility.md).

## Reproducibility and testing

Core tests do not require TUM data. Dataset integration is separate and opt-in. The accepted development workspace produced 75 tests with zero failures; public clean-tree verification is documented in [`docs/reproducibility.md`](docs/reproducibility.md). The fr1/xyz map rebuild was byte-identical under the frozen configuration.

## Known limitations and claim boundary

- Perception precision/recall is measured on deterministic synthetic RGB-D scenes, not a physical camera.
- VO and mapping are evaluated offline on public TUM sequences; no robot deployment or cross-device generalization is claimed.
- VMware rosbag2 tests showed transport loss; PointCloud2 online paths remained usable.
- RViz PointCloud2, Marker, Path, and TF displays worked; the dedicated synthetic demo excludes the Map display because that display had an llvmpipe GLSL issue.
- There is no loop closure, pose-graph optimization, bundle adjustment, IMU fusion, TSDF, OctoMap, semantic mapping, or complete SLAM system.
- Offline algorithm latency must not be interpreted as end-to-end ROS camera FPS.

See [`docs/public_claim_boundary.md`](docs/public_claim_boundary.md) and [`docs/portfolio_results.md`](docs/portfolio_results.md).

## Citation, third-party data, and license

Project citation metadata is in [`CITATION.cff`](CITATION.cff). TUM attribution and dependency notices are in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md). Project source is licensed under [Apache-2.0](LICENSE).

Contact: [a63088168@gmail.com](mailto:a63088168@gmail.com) · GitHub: [SEOKSEOKLAM](https://github.com/SEOKSEOKLAM)
