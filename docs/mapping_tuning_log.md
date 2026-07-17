# Mapping Tuning Log

Development sequence only: fr1/xyz.

1. Initial 5 m, voxel 0.04 m, min observations 1: complete-trajectory evaluation F-score 0.759, p95 0.187 m. Earlier 0.703 figure used the wrong keyframe-only alignment input and is not the final protocol.
2. Repair 1: min observations 2/3 and one 0.06 m voxel candidate. Best 0.760/0.188; rejected.
3. Repair 2: max depth 2.0 m based on distant-point angular error amplification. F-score 0.914, p95 0.117 m; accepted and frozen.

Frozen SHA256: `c3f24c4c2e587bd88cdc9f66a8bf033edbe4fa9b8763fc50f6e17e7e735e893a`. Desk was evaluated once with the frozen parameters and was not used for tuning.
