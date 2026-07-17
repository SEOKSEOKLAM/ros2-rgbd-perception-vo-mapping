# 离线 RGB-D 数据接入

本仓库不自动下载或提交受版权限制的大型数据集。把序列放在 `data/sample_sequence`：

```text
sample_sequence/
├── rgb/000000.png
├── depth/000000.png
├── associations.txt
└── camera.yaml
```

`associations.txt` 每行格式为 `rgb_timestamp rgb/path depth_timestamp depth/path`；注释以 `#` 开头。深度 PNG 应为 16UC1（毫米），或使用 32FC1 文件接口自行扩展。`camera.yaml` 至少包含 `fx/fy/cx/cy`。可使用 TUM RGB-D 等公开序列，但应遵守其许可并自行生成关联文件。
