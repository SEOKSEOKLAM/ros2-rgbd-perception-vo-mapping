# VO-Guided Mapping Architecture

RGB-D frames are synchronized with `/vo/odometry`. Valid VO poses drive keyframe selection, local cloud generation, `p_world = T_world_camera p_camera`, and an incremental colored voxel hash. The bounded map publishes as PointCloud2 in `vo_world` and saves as deterministic ASCII PCD/PLY. Ground truth is absent from the system path and is loaded only by the offline evaluator after map completion.

This is incremental mapping, not full SLAM: there is no loop closure, pose graph, bundle adjustment, or global optimization.
