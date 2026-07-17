# Reproducibility

## Dataset-free build and tests

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test
colcon test-result --verbose
python3 -m unittest discover -s tools/tests -v
```

The C++ tests use synthetic/in-memory data and do not require TUM. Dataset runners are integration evaluations and are not invoked by the dataset-free test suite.

## Synthetic perception smoke test

```bash
./tests/integration_synthetic.sh
```

## TUM data

Review [`../THIRD_PARTY_NOTICES.md`](../THIRD_PARTY_NOTICES.md), then inspect the opt-in downloader:

```bash
./scripts/download_tum_rgbd.sh --help
./scripts/download_tum_rgbd.sh --dry-run
./scripts/download_tum_rgbd.sh --yes
```

It uses only official TUM URLs, resumes with curl, verifies exact compressed sizes, checks gzip integrity and SHA256, preserves archives, and extracts under the ignored `data/tum_rgbd/` directory.

## VO and mapping order

1. Run `tum_rgbd_vo_runner` with the frozen VO YAML.
2. Run `tum_mapping_runner --mode estimated` without a ground-truth argument.
3. Build the no-motion map with the estimated map's fixed keyframe indices.
4. Only after estimated/no-motion maps complete, build the evaluation-only GT oracle reference.
5. Run `map_consistency_evaluator` with the complete VO and GT trajectories for one fixed-scale SE(3) alignment.

Never use GT in estimation, keyframe selection, frame recovery, or fusion. Generated trajectories, maps, and complete logs are local artifacts and must remain outside Git.

## Frozen configuration hashes

- VO YAML: `b3c41c535bf47d63530f6c04ae0f797ab6cba00ec24b752a83a27f78a92b9002`
- Mapping YAML: `c3f24c4c2e587bd88cdc9f66a8bf033edbe4fa9b8763fc50f6e17e7e735e893a`

## Public release verification

The release QA result, exact test count, clean-tree build status, link checks, and script validation are recorded in [`../PUBLIC_RELEASE_CHECKLIST.md`](../PUBLIC_RELEASE_CHECKLIST.md). GitHub CI is not claimed before a remote exists and runs it.

Release QA also removed an install-time dependency on an untracked empty `rgbd_vo_bringup/rviz` directory. This packaging-only correction is required for `git archive` and clean-clone builds and does not change VO behavior.
