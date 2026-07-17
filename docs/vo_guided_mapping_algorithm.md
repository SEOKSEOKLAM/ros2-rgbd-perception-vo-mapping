# VO-Guided Mapping Algorithm

The selector accepts the first valid frame, motion of at least 0.10 m or 8 degrees, or a 15-frame maximum gap, subject to a 3-frame minimum gap and valid VO quality. Depth is restricted to 0.2–2.0 m, sampled at stride 2, filtered at 0.02 m per frame, transformed by frozen VO poses, and accumulated into 0.04 m world voxels. Voxel centroids and RGB are arithmetic means.
