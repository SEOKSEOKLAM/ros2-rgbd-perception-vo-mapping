# rosbag2 丢包诊断

## 前置测量

本机 Jazzy 默认和可用 storage 为 MCAP/SQLite3；`ros2 bag record --help` 支持 MCAP preset、cache 和 QoS override。实际 QoS 为图像/点云 BEST_EFFORT+VOLATILE，障碍物/地图 RELIABLE+VOLATILE，无兼容性错误。15 秒无 recorder 探针测得预计总消息约 676 条；平均序列化大小中 `/points_raw` 约 2,457,737 B，`/points_filtered` 约 1,106,761 B。

## 有界矩阵

|配置|发布率|metadata duration|消息数|7 Topic|transport lost|结论|
|---|---:|---:|---:|---|---:|---|
|默认 MCAP/100 MiB cache|10 Hz|14.009 s|533|是|144|复现|
|MCAP fastwrite/512 MiB|10 Hz|12.200 s|466|是|129|丢失略少，最佳 10 Hz 配置|
|fastwrite/512 MiB|5 Hz|13.967 s|244|是|68|仍非零，降频不是修复|
|fastwrite/512 MiB + 显式 QoS depth=100|10 Hz|13.749 s|507|是|147|队列扩大无效|

四次 recorder 进程均由 15 秒 `timeout --signal=INT` 有界控制；metadata duration 会扣除发现/订阅时间。丢失发生于 transport layer，不是 cache flush 报错。虚拟机下多路大 PointCloud2 的 DDS/CPU/内存带宽是主要限制，未证明磁盘后端为唯一根因。

## 回放

对 `bag_fastwrite` 有界回放，仅播放三路输入，使用 `bag_replay_perception.launch.py` 重新生成 `/points_raw`、`/points_filtered`、`/obstacles`、`/local_costmap`。四路均收到非零 stamp 和 `camera_link` frame，回放后无 player 残留。

结论：回放可用，但零丢失标准未达到，`ROSBAG_STATUS=PARTIAL`。大型 bag 被 `.gitignore` 排除。
