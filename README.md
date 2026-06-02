# PLP_RGBD_SLAM

`PLP_RGBD_SLAM` is an ORB-SLAM3-based RGB-D SLAM research codebase with point, line, and plane features. This archive corresponds to the static point-line-plane baseline before the dynamic weighting module.

This codebase is derived from ORB-SLAM3 and incrementally extended with:

- a PLVS-inspired RGB-D line pipeline
- an Eigen-based RGB-D plane pipeline
- static point / point-line / point-plane / point-line-plane configs for TUM RGB-D evaluation
- viewer overlays for points, lines, and planes
- headless TUM RGB-D execution and local ATE/RPE scripts

## Current baseline scope

The current static baseline provides:

- ORB-SLAM3-compatible RGB-D operation when `Line.on=false`
- point-line RGB-D tracking / local mapping / local BA support
- point-plane and point-line-plane RGB-D tracking / local mapping / local BA support
- reproducible static ablation configs under `Examples/RGB-D/static_plp_baselines/`
- local TUM RGB-D evaluation scripts under `evaluation/`

The internal C++ namespace remains `ORB_SLAM3` on purpose. Internal build targets also stay `ORB_SLAM3` so the code remains easy to diff against upstream ORB-SLAM3.

## Project status

- Static point-line-plane baseline: archived
- Next research phase: dynamic point/line/plane weighting
- Research scope: RGB-D only, focused on low-texture TUM RGB-D and ICL-NUIM style datasets

The current static baseline shows the intended research motivation: line features improve localization accuracy, plane features improve low-texture initialization / coverage, and static plane weighting can degrade ATE. The next step is dynamic weighting.

## Build

Prerequisites remain the same as the upstream ORB-SLAM3-based stack: OpenCV, Eigen3, Pangolin, DBoW2, g2o, Sophus, and optional RealSense support.

Quick build:

```bash
chmod +x build.sh
./build.sh
```

Or use CMake directly:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4 --target ORB_SLAM3 rgbd_tum rgbd_tum_headless
```

This produces:

- `lib/libORB_SLAM3.so`
- example executables in `Examples/*`

## Running RGB-D examples

Before running, extract the vocabulary if needed:

```bash
tar -xf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
```

Interactive viewer run:

```bash
./Examples/RGB-D/rgbd_tum Vocabulary/ORBvoc.txt Examples/RGB-D/TUM3.yaml PATH_TO_SEQUENCE ASSOCIATION_FILE
```

Headless run:

```bash
./Examples/RGB-D/rgbd_tum_headless \
  Vocabulary/ORBvoc.txt \
  Examples/RGB-D/TUM3.yaml \
  PATH_TO_SEQUENCE \
  ASSOCIATION_FILE \
  CameraTrajectory.txt \
  KeyFrameTrajectory.txt
```

Static ablation configs are provided here:

```text
Examples/RGB-D/static_plp_baselines/TUM3_point_only.yaml
Examples/RGB-D/static_plp_baselines/TUM3_point_line.yaml
Examples/RGB-D/static_plp_baselines/TUM3_point_plane.yaml
Examples/RGB-D/static_plp_baselines/TUM3_point_line_plane.yaml
```

Example headless command:

```bash
mkdir -p /tmp/plp_rgbd_slam_near_point_line_plane
./Examples/RGB-D/rgbd_tum_headless \
  Vocabulary/ORBvoc.txt \
  Examples/RGB-D/static_plp_baselines/TUM3_point_line_plane.yaml \
  /path/to/rgbd_dataset_freiburg3_structure_notexture_near \
  /path/to/associations.txt \
  /tmp/plp_rgbd_slam_near_point_line_plane/CameraTrajectory.txt \
  /tmp/plp_rgbd_slam_near_point_line_plane/KeyFrameTrajectory.txt
```

If the TUM sequence does not include an association file, generate one with:

```bash
python3 evaluation/associate.py /path/to/sequence/rgb.txt /path/to/sequence/depth.txt > /path/to/associations.txt
```

## Benchmark entry point

The canonical RGB-D benchmark runner is:

```bash
evaluation/run_tum_rgbd_suite.sh --artifact-root /abs/path/to/artifacts
```

See [evaluation/TUM_RGBD_TEST_SUITE.md](evaluation/TUM_RGBD_TEST_SUITE.md) for details.

## Static Baseline Result

The archived static baseline was checked on:

- `rgbd_dataset_freiburg3_structure_notexture_far`
- `rgbd_dataset_freiburg3_structure_notexture_near`

Summary:

| sequence | config | trajectory frames | ATE RMSE | RPE RMSE |
|---|---:|---:|---:|---:|
| far | point only | 254 | 0.010093751 | 0.008861332 |
| far | point line | 254 | 0.008016321 | 0.008902002 |
| far | point plane | 794 | 0.045310833 | 0.014767727 |
| far | point line plane | 794 | 0.027070962 | 0.013202471 |
| near | point only | 534 | 0.023775520 | 0.016250694 |
| near | point line | 534 | 0.020192007 | 0.015313724 |
| near | point plane | 1053 | 0.776876966 | 0.049375411 |
| near | point line plane | 1053 | 0.780689690 | 0.053109381 |

Interpretation:

- Lines improved ATE on both low-texture sequences.
- Planes greatly improved tracking coverage / early initialization.
- Static plane weighting can strongly degrade ATE, especially on `notexture_near`.
- This archived baseline is the starting point for dynamic point-line-plane weighting.

See [docs/STATIC_PLP_BASELINE.md](docs/STATIC_PLP_BASELINE.md) for the archive notes and reproduction commands.

## Upstream attribution

This repository is based on ORB-SLAM3 and reuses its original license / upstream research lineage. For the original work, please cite the ORB-SLAM3 paper and preserve the upstream license notices in source files.
