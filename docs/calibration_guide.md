# 相机标定指南

打印平整棋盘格，测量单格边长；从不同距离、倾角、画面位置采集至少 10–20 张清晰图片。工具参数顺序：图片目录、内角点行、内角点列、单格米制尺寸、输出 YAML、预览目录。检测使用 `findChessboardCorners`、亚像素优化和 `calibrateCamera`，输出逐图重投影 RMSE 及整体 RMS。

```bash
ros2 run rgbd_perception_ros camera_calibration_tool images 6 9 0.025 camera.yaml preview
# 仅测试合成棋盘格时显式添加：
ros2 run rgbd_perception_ros camera_calibration_tool data/calibration/synthetic_boards 6 9 0.025 synthetic.yaml preview --synthetic
```

退出码 2 表示参数数量错误，3 表示有效图片少于 5，4 表示 2 px 重投影质量门未通过，其他错误返回 1。`--synthetic` 必须显式给出；本仓库合成标定 YAML 不能用于真实相机或冒充真实标定。
