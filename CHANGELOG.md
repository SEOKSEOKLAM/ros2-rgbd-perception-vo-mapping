# Changelog

## [1.0.0-rc1] - 2026-07-17

### Perception V1/V2

- Added C++17 RGB-D projection, filtering, plane segmentation, clustering, AABBs, markers, and local occupancy grid.
- Added deterministic synthetic scenarios, calibration utilities, diagnostics, and corrected noisy-depth plane-residual handling.

### Visual Odometry

- Added ORB/depth/PnP-RANSAC RGB-D VO with validated transform direction, trajectory output, ROS2 Odometry/Path/TF, and fixed-scale SE(3) evaluation on TUM fr1/xyz and held-out fr1/desk.

### VO-Guided Mapping

- Added VO-only keyframe selection, bounded incremental colored voxel hash fusion, deterministic PCD/PLY, ROS2 PointCloud2/path/diagnostics, atomic save service, and post-hoc oracle-reference evaluation.

### Public portfolio release

- Added recruiter-facing README, public-safe accepted result summaries, opt-in TUM downloader, third-party notices, citation metadata, reproducibility guide, release manifest, and strict claim boundary.
- Excluded local acceptance logs, TUM data, bags, PCD/PLY maps, build outputs, and development history from the public repository.
