# 系统架构

输入层提供合成、离线文件和标准相机 Topic 三种模式。合成发布器以同一时间戳和 `camera_link` 发布 BGR8、16UC1、CameraInfo 与真值；离线发布器解析 associations 文件；真实相机入口只做 remap，不绑定厂商 SDK。

处理层是单向 ROS2 数据流：`rgbd_to_cloud_node -> cloud_filter_node -> obstacle_detector_node -> local_occupancy_grid_node`。核心类位于 `rgbd_perception_core`，不依赖 rclcpp，ROS 层只负责同步、转换、参数与发布。图像特征节点与主链路解耦。`local_map -> base_link -> camera_link` 由静态 TF 示例提供；实际机器人必须替换为经过测量的外参。

QoS：相机与点云高带宽链路使用 SensorDataQoS（best effort）；检测、Marker、地图用 reliable 深度 10。所有点云消费者必须与 best-effort 发布端兼容；本项目曾通过集成测试定位并修复 `/points_non_plane` 的 reliable/best-effort 不兼容。ApproximateTime 队列为 10。后台 launch 进入独立进程组，脚本记录组长 PID 并用 trap 只清理该组。
