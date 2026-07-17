# RGB-D VO tuning log

统一初始配置直接用于 fr1/xyz：ORB 2000 features、ratio 0.75、mutual check、EPNP、200 RANSAC iterations、3 px、min 12 inliers、单帧 0.25 m/25 deg。100 帧 smoke coverage 100%，随后完整 fr1/xyz ATE 0.061427 m，达到门槛。

因此没有进行算法参数修复轮次。配置随即冻结，SHA256 为 `b3c41c535bf47d63530f6c04ae0f797ab6cba00ec24b752a83a27f78a92b9002`。fr1/desk 原样运行，未根据验证结果修改 ORB、匹配、PnP 或运动阈值，保持 held-out validation 标签。
