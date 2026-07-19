# Release Notes — v1.0.0-rc2

This release candidate replaces the abbreviated project license notice with the canonical, complete Apache License 2.0 text so that GitHub can identify the repository license as Apache-2.0.

- No algorithms, parameters, data, tests, or reported results changed relative to v1.0.0-rc1.
- `actions/checkout` was upgraded from v4 to v6; the remaining CI build and test procedure is unchanged.
- The project scope and claim boundaries are unchanged.

## v1.0.0-rc1

This release candidate packages the validated RGB-D perception, visual odometry, and VO-guided incremental mapping portfolio as an independent public-safe repository.

Highlights:

- 10 ROS2 Jazzy packages using C++17, OpenCV, PCL, and Eigen.
- Four deterministic perception scenes at Precision/Recall 1.000/1.000.
- TUM fr1/xyz and held-out fr1/desk VO evaluation with 100% associated-frame coverage.
- Bounded deterministic colored point-cloud fusion whose estimated maps outperform no-motion baselines on both sequences.
- ROS2 PointCloud2, Marker, OccupancyGrid, Odometry, Path, TF, diagnostics, and map save interfaces.
- Dataset-free automated tests and opt-in official TUM download workflow.

This is RGB-D visual odometry, not full SLAM. Incremental mapping has no loop closure, pose graph, global optimization, or bundle adjustment. No real-camera deployment is claimed. Offline algorithm throughput is not end-to-end ROS system FPS. RViz and rosbag observations were limited by the VMware environment and are not presented as comprehensive passes.
