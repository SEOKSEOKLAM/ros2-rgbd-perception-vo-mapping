# RGB-D VO interview notes

- 为什么是 3D–2D PnP：上一帧注册深度直接提供度量 3D，当前帧像素提供投影约束，避免单目尺度不确定。
- 最大风险是变换方向。solvePnP 输出 previous→current，而相机在 world 中的 pose 要乘它的逆；本项目用已知变换单测，而非只看轨迹。
- 为什么先离线 runner：隔离 DDS、VM 调度和序列化开销，使算法正确性、确定性和延迟可复现。
- ATE 为什么不用 Sim(3)：RGB-D 已有度量尺度，scale alignment 会掩盖尺度漂移。
- 失败策略：不发布伪运动、不用 GT 恢复，明确 DEGRADED/LOST 并保留失败原因。
