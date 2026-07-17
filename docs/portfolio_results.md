# Public Portfolio Results

These are public-safe summaries of previously accepted local results. No metric was recomputed for the release packaging stage. Full local acceptance artifacts are intentionally excluded from the public repository.

## Perception

Four deterministic synthetic RGB-D scenes used one frozen configuration and 10 warmup plus 100 measured frames each. Single obstacle, multi obstacle, noisy depth, and partial occlusion all achieved Precision/Recall 1.000/1.000. This is synthetic validation, not physical-camera evidence.

The noisy-depth investigation observed 19 clusters for a three-object scene: 16 excess detections were traced to residual tabletop points. Raising the general RANSAC plane threshold from 0.025 m to 0.040 m removed that failure mode. The multi-object evaluation also corrected its association threshold from 0.30 m to 0.35 m; detection count itself did not change.

## Visual odometry

| Sequence | Associated poses | Coverage | ATE RMSE | No-motion ATE | Offline mean latency |
|---|---:|---:|---:|---:|---:|
| TUM fr1/xyz | 792 | 100% | 0.06143 m | 0.18623 m | 22.03 ms/frame |
| TUM fr1/desk held-out | 573 | 100% | 0.09067 m | 0.87140 m | 21.40 ms/frame |

ATE uses one rigid fixed-scale SE(3) alignment. Ground truth is evaluation-only. Offline runner latency is not end-to-end ROS camera FPS.

## VO-guided mapping

| Sequence | Keyframes | Estimated points | Estimated F-score@0.10 m | Symmetric p95 | No-motion F-score |
|---|---:|---:|---:|---:|---:|
| fr1/xyz | 76 | 11,167 | 0.9135 | 0.1168 m | 0.4587 |
| fr1/desk held-out | 93 | 20,222 | 0.8559 | 0.1378 m | 0.3281 |

The xyz map rebuild was byte-identical. The oracle/reference map uses the same RGB-D keyframes and frozen fusion settings but is generated only after the estimated map. No map ICP, per-frame GT correction, Sim(3), or non-rigid alignment contributes to these primary metrics.

## Build and tests

- Accepted development workspace: Release build of 10 packages, 75 tests, 0 failures.
- Mapping-specific C++: 32/32 tests.
- Original four-scene perception regression: all Precision/Recall 1.000.
- Frozen xyz and desk VO trajectories reproduced byte-identically.

Public clean-tree verification is recorded in [`reproducibility.md`](reproducibility.md).

## Platform limitations

- VMware rosbag2 tests had 68–147 transport losses depending on configuration: PARTIAL.
- RViz Map display hit an llvmpipe GLSL issue: PARTIAL.
- PointCloud2, Marker, Path, and TF paths remained usable.
- No personal physical-camera acquisition or real-robot deployment was performed.
- Loop closure, global graph optimization, BA, and complete SLAM are not implemented.
