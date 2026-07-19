# Public Release Checklist

## Repository and privacy

- [x] Independent public repository; original `.git` history not copied.
- [x] Branch is `main`; local author email is `a63088168@gmail.com`.
- [x] Candidate began as an independent two-commit history with no remotes before publication.
- [x] Local acceptance result tree replaced by public-safe summaries.
- [x] Current-tree privacy scan passes before commit; final all-history scan passes after commit.
- [x] No staged or historical file exceeds release limits.

## Documentation

- [x] Recruiter-first README with English first screen and compact Mermaid architecture.
- [x] Relative repository links and official HTTPS external links.
- [x] Accepted metrics, known limitations, public claim boundary, reproducibility, and interview summary.
- [x] TUM/dependency notices, project citation, changelog, release notes, and manifest.
- [x] Five selected images, each below 1 MB and truthfully captioned.
- [x] `CITATION.cff` points to the final public GitHub repository URL.

## Verification

- [x] Isolated Release build of all 10 packages.
- [x] Dataset-free tests pass: colcon 75 tests, 0 failures; Python evaluator 4/4.
- [x] Synthetic perception smoke test passes: required topics, 3/3 obstacles, runtime metrics, and TF.
- [x] README build command and all relative links verified.
- [x] Mermaid, YAML, XML, JSON, CFF, Python, and shell syntax verified.
- [x] No residual project processes after smoke test.
- [x] Separate local clean clone reproduces the 10-package build, 75-test colcon suite, 4-test evaluator suite, and synthetic smoke test.
- [x] `v1.0.0-rc1` tag and GitHub Pre-release recorded as an immutable baseline.
- [x] Canonical Apache License 2.0 text is byte-identical to the official Apache source.
- [x] Release build and dataset-free tests repeated before the rc2 commit.
- [ ] Working tree clean and annotated `v1.0.0-rc2` tag created after main CI and License API gates pass.

## CI

`CI_WORKFLOW_STATUS=CONFIGURED`. Pushes to `main` and tags matching `v*` run the workflow. `actions/checkout@v6` is used for the rc2 release candidate; GitHub Actions run pages remain the authoritative remote record.

## Final local QA record

- First clean-tree QA exposed and fixed one packaging-only issue: `rgbd_vo_bringup` referenced an untracked empty `rviz/` directory.
- Separate clean-clone QA exposed and fixed an over-broad `core.*` ignore rule that omitted the existing `rgbd_perception_core` implementation and header from the first export commit.
- Corrected isolated and clean-clone builds: 10 packages PASS.
- Dataset-free colcon: 75 tests, 0 errors, 0 failures, 0 skipped.
- Python trajectory evaluator: 4 tests PASS.
- Synthetic ROS2 smoke: PASS.
- Complete two-commit history scan: PASS; annotated release-candidate tag created only after the final tracked QA record.
- Rc2 is a license-recognition and CI action update only; algorithms, parameters, data, tests, results, and claim boundaries are unchanged from rc1.
