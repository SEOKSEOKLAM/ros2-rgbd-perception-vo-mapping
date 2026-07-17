# Interview Notes

- Why voxel hash: incremental bounded memory and constant-time expected updates.
- Why keyframes: avoid unbounded full-cloud concatenation while preserving motion coverage.
- Why no-motion: isolates the value supplied by VO poses.
- Why oracle: evaluation-only geometry from the same frames, never a controller input.
- Main limitation: accumulated VO drift cannot be repaired without SLAM back-end functionality.
