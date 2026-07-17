# Release Notes — v1.0.0-rc1

This release candidate packages the validated RGB-D perception, visual odometry, and VO-guided incremental mapping portfolio as an independent public-safe repository.

Highlights:

- 10 ROS2 Jazzy packages using C++17, OpenCV, PCL, and Eigen.
- Four deterministic perception scenes at Precision/Recall 1.000/1.000.
- TUM fr1/xyz and held-out fr1/desk VO evaluation with 100% associated-frame coverage.
- Bounded deterministic colored point-cloud fusion whose estimated maps outperform no-motion baselines on both sequences.
- ROS2 PointCloud2, Marker, OccupancyGrid, Odometry, Path, TF, diagnostics, and map save interfaces.
- Dataset-free automated tests and opt-in official TUM download workflow.

This is not full SLAM. It has no loop closure, pose graph, global optimization, or bundle adjustment. The candidate is local-only until its future GitHub repository and CI are actually created and verified.
