# Resume Bullets Draft

- Implemented C++17/PCL incremental colored RGB-D fusion with a bounded voxel hash and deterministic PCD/PLY output.
- Used frozen RGB-D VO poses and keyframe selection to compress 373k/492k fused samples into 11.2k/20.2k map points on TUM fr1/xyz and fr1/desk.
- Evaluated against independently generated GT-oracle references: F-score@0.10 m 0.914/0.856 and symmetric p95 0.117/0.138 m, both above no-motion baselines.
- Added ROS2 PointCloud2/path/diagnostics publishing and an atomic Trigger-based map save service.
