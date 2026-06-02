# GitHub Backup Guide

This guide records the intended clean backup workflow for the static point-line-plane baseline.

## What should be committed

Commit source code, public configs, evaluation scripts, and concise documentation:

- `include/`
- `src/`
- `CMakeLists.txt`
- `Examples/RGB-D/`
- `Examples/RGB-D/static_plp_baselines/`
- `evaluation/`
- `Vocabulary/ORBvoc.txt.tar.gz`
- `README.md`
- `docs/`
- `LICENSE`

## What should not be committed

Do not commit local datasets, build products, generated trajectories, or large experiment logs:

- `build/`
- `build_step*/`
- `lib/`
- `ARTIFACTS/`
- `CameraTrajectory.txt`
- `KeyFrameTrajectory.txt`
- `Vocabulary/ORBvoc.txt`
- local TUM / ICL-NUIM dataset folders
- local token files or credentials

## Local commit

```bash
git status --short
git add README.md docs .gitignore CMakeLists.txt include src Examples/RGB-D evaluation Vocabulary/ORBvoc.txt.tar.gz build.sh LICENSE
git status --short
git commit -m "Archive static RGB-D point-line-plane SLAM baseline"
git tag static-plp-baseline-20260602
```

## Push with a GitHub token

Use a GitHub personal access token only in the terminal prompt. Do not save it in the repository.

```bash
git push -u origin pl-rgbd-slam-baseline
git push origin static-plp-baseline-20260602
```

If GitHub asks for credentials:

- username: your GitHub username
- password: paste the token, not your GitHub login password

Recommended token permissions for a classic token:

- `repo`

Recommended permissions for a fine-grained token:

- target repository selected
- Contents: Read and write

## Clone verification

After pushing, verify in a clean folder:

```bash
git clone https://github.com/zhangchaofan0725/PLP_RGBD_SLAM.git
cd PLP_RGBD_SLAM
git checkout pl-rgbd-slam-baseline
tar -xf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4 --target ORB_SLAM3 rgbd_tum_headless
```
