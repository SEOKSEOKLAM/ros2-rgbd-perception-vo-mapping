# ORB + Depth + PnP-RANSAC algorithm

约定 `T_a_b` 将 b 坐标变换到 a。上一帧关键点 `(u,v)` 通过配置的 `depth_scale` 得到 Z，并使用复用的 CameraModel 参数计算 `X=(u-cx)Z/fx`、`Y=(v-cy)Z/fy`。当前帧匹配像素是 2D observation，因此 OpenCV PnP 返回 `T_current_previous`。世界坐标固定为首帧相机坐标：

`T_world_current = T_world_previous * inverse(T_current_previous)`。

ORB 两序列使用同一配置。匹配采用 k=2 Hamming KNN、Lowe ratio 0.75、双向一致性和唯一 query/train 索引。深度默认最近邻采样，过滤 0、非有限值及 0.2–5.0 m 外数据。PnP 使用 EPNP、200 次 RANSAC、3 px、0.999 confidence，并以 LM 细化内点。

位姿必须满足内点数/率、RMSE、单帧平移/旋转、旋转正交性、det=1 和有限数检查；失败不返回伪成功单位变换，也不累计。状态为 UNINITIALIZED/TRACKING/DEGRADED/LOST。
