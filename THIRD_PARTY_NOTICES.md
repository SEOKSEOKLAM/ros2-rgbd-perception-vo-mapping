# Third-Party Notices

This repository contains original project code that uses the following public software and data. It does not redistribute the TUM RGB-D sequences.

## TUM RGB-D Dataset

- Dataset: [TUM RGB-D Benchmark](https://cvg.cit.tum.de/data/datasets/rgbd-dataset)
- License: [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/)
- Citation: Jürgen Sturm, Nikolas Engelhard, Felix Endres, Wolfram Burgard, and Daniel Cremers, “A Benchmark for the Evaluation of RGB-D SLAM Systems,” IROS 2012.
- Official sequence URLs used by the opt-in downloader:
  - `https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.tgz`
  - `https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_desk.tgz`

Users must review and comply with the dataset license and provide attribution when publishing derived results.

## Software dependencies

- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) — individual packages use their declared upstream licenses.
- [OpenCV](https://opencv.org/license/) — Apache License 2.0.
- [Point Cloud Library (PCL)](https://pointclouds.org/) — BSD license.
- [Eigen](https://eigen.tuxfamily.org/) — primarily MPL2; see the upstream licensing page and source headers.
- [GoogleTest](https://github.com/google/googletest) — BSD 3-Clause license.

No large third-party license text or TUM data is copied into this repository. Dependency code is linked through system/ROS packages rather than vendored here.
