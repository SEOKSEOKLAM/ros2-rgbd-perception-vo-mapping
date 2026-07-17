# 3–5 Minute Interview Project Summary

## 1. Why

The project demonstrates the full engineering chain around RGB-D robotics data: geometric perception, camera-motion estimation, bounded map fusion, ROS2 integration, numerical testing, and honest public-dataset evaluation.

## 2. System scope

Synchronized color/depth becomes a metric colored cloud. One branch filters and detects obstacles; another estimates camera motion with ORB/depth/PnP; validated VO poses select keyframes and transform clouds into a bounded world-frame voxel map.

## 3. Perception

The C++ core implements pinhole back-projection, PassThrough/VoxelGrid/outlier filtering, constrained RANSAC plane removal, KdTree Euclidean clustering, visible-point AABBs, and XY occupancy projection. Four deterministic scenes achieved Precision/Recall 1.000/1.000.

## 4. Visual odometry

ORB descriptors are matched with ratio and mutual checks. Previous-frame depth lifts features into 3D, PnP-RANSAC estimates `T_current_previous`, and accumulation uses `T_world_current = T_world_previous × inverse(T_current_previous)`. Direction is covered by numerical tests. TUM xyz/desk ATE RMSE was 0.061/0.091 m with full associated-frame coverage.

## 5. Mapping

Valid VO states and 0.10 m/8 degree motion thresholds select keyframes. Each local colored cloud is transformed by `T_world_camera` and integrated into a 0.04 m signed-64-bit voxel hash. Sorted serialization gives deterministic output without repeatedly copying or filtering the whole map.

## 6. Two key algorithm questions

First, transform direction: PnP maps previous-camera 3D into the current image, so the returned transform must be inverted during world-pose accumulation. Second, evaluation alignment: fixed-scale SE(3) removes only an arbitrary global coordinate-frame offset; Sim(3) would conceal metric scale error from RGB-D VO.

## 7. Most important debugging case

The noisy-depth scene initially produced 19 clusters for three objects. Diagnostics localized 16 excess detections to tabletop residuals, not clustering itself. The general RANSAC plane threshold was changed from 0.025 to 0.040 m and the four-scene regression was rerun. A separate reporting lesson was to keep source rate, subscriber output rate, serial algorithm throughput, and end-to-end latency distinct.

## 8. Quantitative result

Perception achieved 1.000/1.000 Precision/Recall in four synthetic scenes. VO ATE was 0.061 m on xyz and 0.091 m on held-out desk. Map F-score@0.10 m was 0.914/0.856, versus no-motion 0.459/0.328. The workspace had 75 tests with zero failures.

## 9. Truthfulness boundary

VO is not SLAM because it has no loop closure or global optimization. The GT oracle map is built only after the system map and is used solely for post-hoc evaluation. It never corrects frames. Optional ICP was not run because VO-only passed both gates; no ICP benefit is claimed.

## 10. Next step

A future research system could add loop closure, pose-graph optimization, IMU fusion, and physical-camera/robot validation. Those are explicitly outside this finished portfolio release.
