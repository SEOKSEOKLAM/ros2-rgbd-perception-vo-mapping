# 算法说明

## 投影与预处理

深度转点云按针孔模型逐像素计算，不调用黑盒转换器。16 位深度乘 `depth_scale`；32 位浮点按米。尺寸、内参和编码不合法时抛出清晰异常。PassThrough 先裁剪 Z，VoxelGrid 用叶素代表点降低密度；StatisticalOutlierRemoval 与 RadiusOutlierRemoval 均已实现，但合成默认关闭 SOR，因为首轮测试发现它会清掉单障碍表面。

## 分割、聚类与 AABB

PCL SACSegmentation 使用 RANSAC 最大化距离阈值内的平面内点，可选法向轴约束。没有可靠平面时保留输入。非平面点交给 KdTree 欧式聚类；每簇计算 min/max、几何中心、可见尺寸和点数。ID 只保证单帧唯一，不是跨帧跟踪 ID。

## 栅格与评价

`cell=floor((world-origin)/resolution)`，越界点跳过；圆形离散核实现膨胀。benchmark 用最近邻和最大 0.30 m 门限逐帧匹配。该方法无法处理类别、复杂遮挡或最优二分图关联，且完整真值中心与可见前表面 AABB 中心存在偏差。
