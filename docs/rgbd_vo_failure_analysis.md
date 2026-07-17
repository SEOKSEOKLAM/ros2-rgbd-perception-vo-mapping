# RGB-D VO failure analysis

本次冻结配置在 fr1/xyz 的 792 个关联帧和 fr1/desk 的 573 个关联帧上均未发生 PnP 拒绝、DEGRADED 或 LOST，因此 `failure_events.csv` 只有表头，没有真实失败图可诚实展示。

实现会记录 keypoints、各级匹配数、有效深度、内点、内点率、重投影 RMSE、运动量、状态和具体原因。未来失败应优先按运动模糊、低/重复纹理、动态物体、深度缺失、快速旋转、PnP 退化和错误累计分类；只保存代表性 RGB/匹配图，不使用 ground truth 恢复。
