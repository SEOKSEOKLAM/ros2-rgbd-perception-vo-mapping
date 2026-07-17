#!/usr/bin/env python3
import csv, pathlib, sys
p=pathlib.Path(sys.argv[1]); rows=list(csv.DictReader(p.open())); single=next(r for r in rows if r['scene']=='single_obstacle'); partial=next(r for r in rows if r['scene']=='partial_occlusion'); noisy=next(r for r in rows if r['scene']=='noisy_depth')
reductions=[float(r['point_reduction_ratio'])*100 for r in rows if r['point_reduction_ratio']!='N/A']
latencies=[float(r['end_to_end_latency_ms']) for r in rows if r['end_to_end_latency_ms']!='N/A']
text=f'''# 简历项目描述草稿（由 benchmark.csv 自动生成）

## 基于 ROS2 与 RGB-D 点云的机器人环境感知与障碍物检测系统

技术栈：C++17、ROS 2 Jazzy、OpenCV、PCL、Eigen、CMake、TF2、RViz2

- 用 C++17 实现 16UC1/32FC1 深度反投影、体素滤波、RANSAC 平面移除、KdTree 欧式聚类、AABB 与二维局部占据栅格，并封装为 4 个 ROS2 包和 8 个数据流节点。
- 基于确定性合成 RGB-D 序列完成验证；单障碍场景 {single['frame_count']} 帧 recall={single['recall']}，部分遮挡场景 {partial['frame_count']} 帧 recall={partial['recall']}。
- 在本机四个合成场景实测点云压缩比例 {min(reductions):.1f}%–{max(reductions):.1f}%，端到端消息链路平均延迟 {min(latencies):.3f}–{max(latencies):.3f} ms。
- 建立 gtest、Topic/TF 集成检查、rosbag2 和四场景 benchmark；噪声场景 precision={noisy['precision']}，如实定位为未调参的过分割限制，未宣称真实相机部署。

> 数字来源：`results/latest/benchmark.csv`。若重新 benchmark，必须重新运行本生成器。
'''
pathlib.Path('docs/resume_bullets_draft.md').write_text(text)
