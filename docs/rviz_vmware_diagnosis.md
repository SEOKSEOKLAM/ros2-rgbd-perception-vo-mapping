# RViz / VMware 图形诊断

环境为 Wayland，`DISPLAY=:0`；GLX direct rendering 可用，但 renderer 是 Mesa llvmpipe（非硬件加速），OpenGL/GLSL 4.5。

|配置|结果|
|---|---|
|Grid + TF|7 秒有界运行，无 GLSL 错误|
|+ PointCloud2|无 GLSL 错误|
|+ MarkerArray|无 GLSL 错误|
|+ Map|稳定触发 `active samplers with a different type refer to the same texture image unit`|
|Map + xcb + `LIBGL_ALWAYS_SOFTWARE=1`|同样错误|

因此故障被隔离到 RViz Map Display 的 GLSL 1.20 indexed image shader 与当前 Mesa/llvmpipe 组合；点云和 Marker Display 不受影响。未修改系统全局 Mesa 设置。

`tools/offline_visualizer.py` 从一次相同 stamp 的实际 `/points_filtered`、`/points_non_plane`、`/obstacles`、`/local_costmap` 生成四张图，标题均明确写有 “Offline visualization”。证据在 `results/20260717_012129_v2/offline_visualization/`，不是 RViz 截图。状态为 `RVIZ_STATUS=PARTIAL`。
