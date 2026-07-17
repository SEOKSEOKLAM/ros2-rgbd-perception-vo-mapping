# Resume bullets draft

- 使用 C++17、OpenCV 与 ROS2 Jazzy 实现 ORB + Depth + PnP-RANSAC RGB-D 视觉里程计，包含时间关联、运动拒绝、状态机与 TUM 格式轨迹输出。
- 在 TUM RGB-D 公开真实序列 fr1/xyz、fr1/desk 上以固定尺度 SE(3) 评估，ATE RMSE 分别为 0.061 m、0.091 m，coverage 均为 100%。
- 构建独立 ATE/RPE/no-motion baseline 评估与轨迹图表，冻结配置可重复运行，fr1/xyz 轨迹逐字节一致。
- 发布 ROS2 Odometry、Path、TF、diagnostics 和特征 debug 图像；离线 C++ core 两序列平均处理延迟约 22 ms 与 21 ms。
