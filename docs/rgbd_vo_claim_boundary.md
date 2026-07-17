# RGB-D VO claim boundary

已完成：C++17 ORB 特征、深度恢复 3D、Hamming 匹配、PnP-RANSAC/LM、运动验证、位姿累计、状态机、TUM 公开真实 RGB-D 离线 ATE/RPE/coverage/延迟评估、no-motion baseline，以及 ROS2 Odometry/Path/TF/debug/diagnostics 接口。

没有完成：回环检测、全局位姿图优化、Bundle Adjustment、完整 SLAM、IMU 融合、本人真实相机采集、真实机器人部署、长时间生产级稳定性。

因此可称为“在 TUM 公开真实数据集评估的 RGB-D Visual Odometry 原型”，不得称为完整 SLAM、真实设备部署或生产级实时系统。离线 core 吞吐不能冒充完整 ROS FPS；Odometry covariance 使用 -1 sentinel 表示未知，未做统计标定。
