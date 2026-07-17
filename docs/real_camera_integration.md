# 真实相机接入

先确认彩色与深度已对齐到同一相机模型；若没有对齐，不能直接复用彩色像素。检查编码（常见 16UC1 毫米或 32FC1 米）、CameraInfo 的 K 矩阵、frame_id、时间同步和 QoS，再通过 `real_camera_perception.launch.py` remap。

RealSense 常见示例：color `/camera/camera/color/image_raw`，aligned depth `/camera/camera/aligned_depth_to_color/image_raw`，info `/camera/camera/color/camera_info`。Orbbec 名称依驱动版本变化，应以 `ros2 topic list -t` 为准。测量 `base_link -> camera_link` 外参并替换示例中的单位变换；不要把 identity TF 用于真实机器人。

建议录制短 bag，先离线调 `depth_scale/min_depth/max_depth/plane_distance_threshold/cluster_tolerance`，再做现场 RViz 检查。本项目尚未在 RealSense 或 Orbbec 硬件上验证。
