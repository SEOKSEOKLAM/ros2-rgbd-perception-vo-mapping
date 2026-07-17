# 项目真实性与声明边界（V2）

## 已完成并有证据

- C++17 针孔反投影、点云裁剪/体素/离群滤波、PCL RANSAC 平面分割、KdTree 欧式聚类、可见点 AABB、Marker 和局部 OccupancyGrid。
- 四个固定种子合成场景统一配置回归；每场景 10 帧预热 + 100 帧统计，检测 P/R 均为 1.000。
- 4 个 ROS2 package Release 构建；18 个 colcon tests 全通过，其中 17 个核心 gtest；本轮新增局部深度异常值测试。
- V2 带 header 的逐帧阶段指标、同时间戳真值关联，以及 source/output/throughput/e2e 的分离定义。
- rosbag 四组有界矩阵、7 Topic bag info 和输入回放再生成下游输出。
- RViz Display 隔离与实际 Topic 离线可视化。

## 仅在确定性合成 RGB-D 验证

检测精度、点云点数、阶段耗时、端到端延迟、局部栅格、标定流程、rosbag 和可视化。真值只用于离线评测/诊断，不进入控制或检测输出。

## PARTIAL

- `ROSBAG_STATUS=PARTIAL`：15 秒 recorder 进程的四组测试均含 7 Topic，但 transport loss 为 68–147，未达到零丢失标准；fastwrite + 512 MiB 缓存不能消除。
- `RVIZ_STATUS=PARTIAL`：Grid/TF、PointCloud2、MarkerArray 正常加载；只有 Map Display 在 Mesa llvmpipe 上触发 GLSL sampler 冲突。xcb 和软件渲染均无效。提供的 PNG 是实际 Topic 离线绘图，不是 RViz 截图。
- ROS 图的多进程输出仅 1.716–3.000 Hz，虽然阶段吞吐估计为 20.827–48.292 Hz；不称为稳定实时系统。

## 未验证

真实 RealSense/Orbbec、真实噪声与深度对齐、实测外参、强光/反光/飞点、长时运行、硬件温漂、跨传感器泛化、跨帧 ID/跟踪、视觉里程计、SLAM、深度学习、CUDA 与机器人控制。

## 不能声称

不能声称真实机器人部署、真实相机成功率、生产级鲁棒性、稳定实时 10/30 FPS、完整物体 3D 框、SLAM、时序跟踪或真实相机标定精度。
