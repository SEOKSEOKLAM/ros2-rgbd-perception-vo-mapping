# Public Release Manifest

Repository: `SEOKSEOKLAM/ros2-rgbd-perception-vo-mapping`
URL: `https://github.com/SEOKSEOKLAM/ros2-rgbd-perception-vo-mapping`
Description: C++17/ROS2 RGB-D perception, ORB-PnP visual odometry, and VO-guided incremental 3D mapping evaluated on TUM RGB-D.

## ROS2 packages (10)

1. `rgbd_perception_msgs`
2. `rgbd_perception_core`
3. `rgbd_perception_ros`
4. `rgbd_perception_bringup`
5. `rgbd_vo_core`
6. `rgbd_vo_ros`
7. `rgbd_vo_bringup`
8. `rgbd_mapping_core`
9. `rgbd_mapping_ros`
10. `rgbd_mapping_bringup`

## Main executables

- Perception: `synthetic_rgbd_publisher`, `rgbd_to_cloud_node`, `cloud_filter_node`, `obstacle_detector_node`, `local_occupancy_grid_node`, `image_feature_node`, `benchmark_metrics_node`, `offline_rgbd_publisher`, `camera_calibration_tool`.
- VO: `tum_rgbd_vo_runner`, `rgbd_vo_node`, `tum_rgbd_publisher`.
- Mapping: `tum_mapping_runner`, `map_consistency_evaluator`, `vo_guided_mapping_node`, `map_status_publisher`.

## Launch and configuration

- Perception: synthetic, offline, bag replay, and real-camera interface launches; frozen perception and ablation YAML; RViz diagnostic configs.
- VO: TUM and camera-interface launches; core/ROS VO YAML.
- Mapping: xyz, desk, and live VO-mapping launches; offline/ROS mapping YAML; PointCloud2-only RViz config.

## Tests

- C++: `rgbd_perception_core/test/test_core.cpp`, `rgbd_vo_core/test/test_vo.cpp`, `rgbd_mapping_core/test/test_mapping.cpp`.
- Python: `tools/tests/test_evaluate_rgbd_vo.py`.
- ROS2 smoke: `tests/integration_synthetic.sh`.

## Selected public evidence

- Accepted numeric summary: [`docs/portfolio_results.md`](docs/portfolio_results.md).
- Machine-readable accepted metrics: [`docs/portfolio_metrics.json`](docs/portfolio_metrics.json).
- Five small portfolio images under `docs/images/portfolio/`.
- Architecture, algorithm, evaluation, tuning, interview, and claim-boundary documents under `docs/`.

## Licensing and release metadata

- `LICENSE` — canonical complete Apache License 2.0 text, byte-identical to the official Apache source used for rc2 QA.
- `THIRD_PARTY_NOTICES.md` — TUM attribution and dependency notices.
- `CITATION.cff`, `CHANGELOG.md`, `RELEASE_NOTES.md`.
- `PUBLIC_RELEASE_CHECKLIST.md` and this manifest.

## Deliberately excluded

- TUM RGB-D data and compressed archives.
- PCD/PLY maps, rosbag2/MCAP/DB3, complete runtime results, and local acceptance logs.
- build/install/log directories, caches, core dumps, temporary screenshots, and private audit reports.
- Original private development Git history.

## Reproduction entry points

- Dataset-free: README Quick Start A and [`docs/reproducibility.md`](docs/reproducibility.md).
- Synthetic smoke: `tests/integration_synthetic.sh`.
- Opt-in TUM download: `scripts/download_tum_rgbd.sh`.
- Candidate commit: the commit referenced by annotated tag `v1.0.0-rc2` after the main CI, GitHub License API, and tag CI gates pass.

Rc2 changes only license/release metadata and the `actions/checkout` major version. Algorithms, parameters, data, tests, results, and public claim boundaries are unchanged from rc1.

Suggested topics: `ros2`, `robotics`, `rgbd`, `computer-vision`, `visual-odometry`, `point-cloud`, `pcl`, `opencv`, `cpp`, `3d-mapping`.
