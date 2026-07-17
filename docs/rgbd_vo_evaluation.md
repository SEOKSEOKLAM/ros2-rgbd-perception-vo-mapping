# RGB-D VO evaluation

评估器在算法完成后读取 TUM ground truth，以不超过 0.02 s 的最近唯一时间戳关联估计轨迹。ATE 使用 Kabsch 刚体 SE(3) 对齐，scale 固定为 1；RPE 使用固定 delta=30 个已关联姿态。no-motion baseline 在相同估计时间戳重复首姿态并使用同一评估器。

|序列|ATE RMSE / median / p95|RPE trans RMSE / median|RPE rot RMSE / median|path ratio|no-motion ATE|
|---|---|---|---|---:|---:|
|fr1/xyz|0.061427 / 0.049676 / 0.108280 m|0.036331 / 0.027319 m|2.1343 / 1.6597 deg|1.01263|0.186227 m|
|fr1/desk|0.090674 / 0.079701 / 0.159069 m|0.047432 / 0.040992 m|3.3367 / 2.8173 deg|1.03821|0.871404 m|

两序列 coverage 均为 100%，且均优于 baseline。评估数学由 3 个 C++ 合成测试和 4 个 Python 合成测试覆盖，包括零误差、刚体变换、尺度误差不被隐藏、已知旋转 RPE 和时间戳排除。
