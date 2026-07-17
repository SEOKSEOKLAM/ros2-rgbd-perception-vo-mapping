# 简历项目描述草稿（V2 实测）

## 基于 ROS2 与 RGB-D 点云的机器人环境感知系统

技术栈：C++17、ROS 2 Jazzy、OpenCV、PCL、Eigen、CMake、TF2、RViz2

- 用 C++17 实现 RGB-D 针孔反投影、点云滤波、RANSAC 平面移除、KdTree 欧式聚类、可见点 AABB 与二维局部占据栅格，封装为 4 个 ROS2 package。
- 通过逐簇几何诊断定位 noisy_depth 的 16 个误检均为主平面残留，以统一 RANSAC 阈值修复将 19/3 降至 3/3；四个确定性合成 RGB-D 场景各 100 帧 P/R 均为 1.000。
- 重构带 header 的逐帧 benchmark，区分 10.000 Hz source、1.716–3.000 Hz ROS 输出与 20.827–48.292 Hz 算法阶段吞吐估计，实测端到端均值 27.269–51.959 ms。
- 建立 18 项自动测试、ASan 核心回归、rosbag 有界录制/回放和 RViz Display 隔离；明确披露 rosbag transport loss 与 VMware/Mesa Map 插件限制，未宣称真实相机部署或 SLAM。

数字来源：`results/20260717_012129_v2/benchmark.csv`。multi 的 V2 P/R 还包含评测匹配阈值从 0.30 m 修正为 0.35 m，不能描述为新增检测能力。
