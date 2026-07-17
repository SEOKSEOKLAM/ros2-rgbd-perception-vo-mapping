# RGB-D VO architecture

`rgbd_vo_core` 是 C++17、ROS 通信无关的算法库与离线 runner；`rgbd_vo_ros` 提供同步订阅、Odometry/Path/TF/debug/diagnostics 和 TUM publisher；`rgbd_vo_bringup` 提供统一参数、TUM launch 与相机 remap launch。Perception V2 仅通过其 `CameraModel` 被复用，默认点云行为未修改。

数据依次经过最近时间戳关联、ORB、Hamming KNN、ratio/mutual/重复索引去除、上一帧深度反投影、PnP-RANSAC、LM 内点细化、运动验证、状态机与位姿累计。离线 runner 是性能和算法验收主路径；ROS 只验证接口与数据流。

Ground truth 与 runner/ROS 节点完全隔离，只由 `tools/evaluate_rgbd_vo.py` 在轨迹生成后读取。
