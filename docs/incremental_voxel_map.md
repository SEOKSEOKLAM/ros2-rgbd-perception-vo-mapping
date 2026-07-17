# Incremental Voxel Hash Map

Voxel indices use signed 64-bit `floor(coordinate / voxel_size)` and a stable hash. Each accumulator stores XYZ/RGB sums, observation count, and last keyframe. Integration preflights the two-million-voxel bound atomically, rejects non-finite/overflowing points, and never copies or refilters the complete map per frame. Serialization sorts voxel keys, producing byte-identical PCD for identical input/configuration.
