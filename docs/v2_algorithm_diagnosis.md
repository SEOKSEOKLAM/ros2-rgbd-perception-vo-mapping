# V2 算法诊断

## 证据方法

`tools/cluster_diagnostics.py` 按同一 header stamp 关联 C++ `/obstacle_clouds`、`/obstacles` 与合成真值。它输出 cluster ID、点数、质心、XYZ AABB、相机距离、Y 高度范围、最近簇距离、真值匹配和诊断平面残留比例。已知合成平面 z=3 m 只用于离线分类，不进入检测算法。

## noisy_depth

V1 的 19 个簇中，3 个与真实障碍物匹配，点数为 1612、1241、1111；另外 16 个簇位于 z≈2.967–3.004 m，平面残留比例全部为 1.0，点数范围 22–194。它们不是单一物体碎片或随机孤点，主因是 12 mm 深度噪声在 0.025 m RANSAC 带宽外留下连通平面片。

结论：输入零深度已被过滤；增大 `min_cluster_size` 会掩盖而非解决；`cluster_tolerance` 也不是主因。最小且通用的修复是把 plane distance threshold 调到 0.040 m。

## multi 与 partial

multi 实际始终输出 3 个簇。真值距离分别约 0.190503、0.250250、0.300511 m；第三个只比旧 0.30 m 匹配阈值大 0.511 mm。偏差来自完整物体中心和可见前表面中心的定义差异。partial 的两簇真值距离约 0.250381、0.289800 m，未发生过分割。

完整逐簇 CSV 位于 `results/20260717_012129_v2/diagnostics/`。
