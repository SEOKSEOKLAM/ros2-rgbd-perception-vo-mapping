# Map Evaluation Method

Estimated, no-motion, and GT-oracle maps use identical RGB-D keyframe indices and fusion parameters. Only after the primary estimated map is complete, GT creates the reference map. A single fixed-scale SE(3), computed from the complete associated VO/GT trajectories, transforms the whole estimated map. No Sim(3), per-frame GT correction, map ICP, or non-rigid alignment is used. Bidirectional nearest-neighbor distances and precision/recall/F-score at 0.03, 0.05, and 0.10 m are reported after deterministic 0.03 m evaluation downsampling.
