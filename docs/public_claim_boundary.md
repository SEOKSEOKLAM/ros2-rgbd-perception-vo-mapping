# Public Claim Boundary

## Implemented and validated

- C++17/ROS2 RGB-D perception.
- Point-cloud filtering, RANSAC plane segmentation, Euclidean clustering, visible-point AABBs, markers, and local occupancy grid.
- ORB + depth + PnP-RANSAC visual odometry.
- Offline evaluation on public TUM RGB-D fr1/xyz and held-out fr1/desk.
- VO-guided keyframes and bounded incremental colored voxel hash mapping.
- ROS2 PointCloud2, Odometry, Path, TF, diagnostics, and save interfaces.
- Automated numerical/unit tests, deterministic synthetic regression, and reproducible frozen outputs.

## Not implemented or claimed

- Complete SLAM, loop closure, global pose-graph optimization, or bundle adjustment.
- IMU fusion, TSDF, OctoMap, semantic mapping, or learned perception.
- Personal physical-camera collection, real-robot deployment, production-grade real time, or cross-device generalization.
- ICP benefit: optional ICP was not run because the VO-only system already passed development and held-out gates.

## Environment limitations

- rosbag2 showed transport loss under VMware; bag validation remains PARTIAL.
- RViz Map display showed an llvmpipe GLSL problem; that display remains PARTIAL.
- RViz PointCloud2, Marker, Path, and TF evidence remained usable.

Source rate, subscriber output rate, serial algorithm throughput, and end-to-end latency are different measurements and must not be conflated.
