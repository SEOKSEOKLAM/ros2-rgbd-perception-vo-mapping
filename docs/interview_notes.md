# 面试追问笔记（V2）

- 反投影：`X=(u-cx)Z/fx`、`Y=(v-cy)Z/fy`；16UC1 乘 depth scale，32FC1 按米，先过滤 0/NaN/Inf/范围外深度。
- V2 根因：noisy_depth 的 16 个未匹配簇 z≈2.967–3.004 m，诊断平面残留比例均为 1.0，且部分包含 22–194 点，因此不能只靠提高 `min_cluster_size` 掩盖。
- 最终修复：将通用 RANSAC plane distance 从 0.025 m 调到 0.040 m。局部 3×3 median-deviation 过滤只消掉 2 个误簇且投影约从 3–6 ms 增到 17–18 ms，所以保留为可选、默认关闭。
- multi 的 3 个簇从 V1 就已检出。第三簇可见前表面 AABB 中心距完整真值中心 0.300511 m；V2 评测阈值 0.35 m 是测量定义修正，不是算法找回目标。
- 三种频率：source 是相机/发布器输入；output 是 ROS 链末端观察值；throughput 是各 C++ 阶段均值之和的倒数。它们受不同瓶颈影响。
- e2e：collector 收到深度到收到同 stamp 检测，包含 DDS/队列；stage latency 用 steady clock，只含算法段。
- rosbag：7 Topic 约含 2.46 MB 的 raw cloud 和 1.11 MB 的 filtered cloud；默认 15 秒期望约 676 条，实录 533 且 recorder 报 lost 144。缓存/fastwrite/降频都未清零，故 PARTIAL。
- RViz：逐层加入 Display 后只在 Map 触发 GLSL sampler 错误，说明点云和 Marker 数据链正常，故用实际 Topic 离线 PNG 补充证据。
- 工程边界：局部 OccupancyGrid 不是 SLAM；单帧 ID 不是 tracking；合成 benchmark 不是真实硬件部署。
- 优化方向：composition/loaned message、减少 ROS↔PCL 拷贝、关闭非必要图像支路、测量 DDS 配置；先 profiling 再改分辨率或质量参数。
