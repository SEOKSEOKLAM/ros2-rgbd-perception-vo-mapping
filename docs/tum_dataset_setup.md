# TUM RGB-D dataset setup

数据来自 [TUM RGB-D Dataset and Benchmark](https://cvg.cit.tum.de/data/datasets/rgbd-dataset)，许可为 CC BY 4.0。使用时引用：J. Sturm, N. Engelhard, F. Endres, W. Burgard, D. Cremers, “A Benchmark for the Evaluation of RGB-D SLAM Systems,” IROS 2012。

官方压缩包：[fr1/xyz](https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.tgz) 和 [fr1/desk](https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_desk.tgz)。本次 SHA256 分别为 `a0236d97b8c30cd93b653656d2b6c293ff7c982a4130ef2a1a8beecdb124ef98`、`e983d6830916e66dc4a46a71368046b149b283de87769690e7aa4e0b9483530c`。

数据放在 `data/tum_rgbd/`，整个目录被 Git 忽略。PNG 深度值除以 5000 得到米，即配置 scale=0.0002。TUM 的 RGB 与 Depth 已由 OpenNI 配准到像素一一对应，但时间戳不同，因此使用不超过 0.02 s 的最近唯一关联。数据、压缩包和 ground truth 均不得提交。
