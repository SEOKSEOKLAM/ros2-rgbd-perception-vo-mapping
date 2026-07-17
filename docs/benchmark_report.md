# V2 Benchmark 报告

正式结果位于 `results/20260717_012129_v2/benchmark.csv`。四个场景都使用固定种子 42、同一份默认 `perception.yaml`、10 帧预热和 100 个有效输出帧。数据仅来自确定性合成 RGB-D。

## V2 定义

- C++ 节点用 `steady_clock` 测量 projection、filtering、segmentation、clustering，并发布带原始 header 的 `StageMetrics`。
- collector 只关联完全相同时间戳的深度输入、阶段指标、检测和真值；不再用“最新真值”或无 header 的 Float 指标。
- `source_publish_rate_hz` 来自深度 header；`output_rate_hz` 是 collector 墙钟收到检测的频率；`processing_throughput_estimate_hz = 1000 / sum(stage_mean)`，三者不是同一个量。
- `end_to_end` 从 collector 收到深度消息至收到同时间戳检测消息，包含进程间传输、排队和算法计算。
- 匹配阈值为 0.35 m。检测框是可见前表面的 AABB，而真值是完整物体中心；V1 的 0.30 m 会把 multi 中距离 0.300511 m 的已检测簇判为未匹配。

## 正式结果

|场景|source Hz|output Hz|throughput Hz|projection mean/p50/p95 ms|filtering mean/p50/p95 ms|segmentation mean/p50/p95 ms|clustering mean/p50/p95 ms|e2e mean/p50/p95 ms|P/R|
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|single_obstacle|10.000|3.000|48.292|2.364/2.300/2.771|10.635/10.600/11.347|5.767/5.700/6.450|1.942/1.917/2.284|30.324/30.286/32.893|1.000/1.000|
|multi_obstacle|10.000|2.157|27.926|2.548/2.389/3.589|10.593/10.551/11.675|6.436/6.406/7.106|16.232/16.214/17.372|41.111/41.256/43.583|1.000/1.000|
|noisy_depth|10.000|2.195|20.827|2.491/2.416/3.176|10.837/10.684/12.176|6.460/6.283/7.787|28.227/28.232/29.800|51.959/51.964/55.280|1.000/1.000|
|partial_occlusion|10.000|1.716|45.220|2.713/2.635/3.340|10.471/10.437/11.411|6.224/6.299/6.778|2.706/2.700/3.165|27.269/27.589/29.319|1.000/1.000|

raw 点数为 76009–76800，filtered 为 34582–40009，non-plane 为 480–4013。collector 回调 CPU p95 仅 0.0078–0.0086 ms，不是瓶颈。

## 解释

输出频率明显低于 source 和串行阶段吞吐估计。`output_source_span_rate_hz` 与收到消息的 `output_rate_hz` 几乎相同，说明不是 collector 积压；主要限制在多进程 PointCloud2 序列化/DDS 传输、浅队列丢帧和虚拟机调度。该结果支持“算法阶段约 20.8–48.3 Hz 的串行吞吐估计”，不支持“系统稳定实时 10/30 FPS”。

V1 与 V2 的完整对比见 `docs/v1_v2_comparison.md`，消融见 `docs/v2_ablation_report.md`。
