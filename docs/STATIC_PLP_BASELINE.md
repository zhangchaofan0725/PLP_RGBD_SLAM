# Static Point-Line-Plane Baseline

Date: 2026-06-02

This archive is the static point-line-plane SLAM baseline before the dynamic weighting module.

## Scope

This repository focuses on RGB-D SLAM. The intended evaluation datasets are public RGB-D datasets such as TUM RGB-D and ICL-NUIM.

The static ablation configs are:

- `Examples/RGB-D/static_plp_baselines/TUM3_point_only.yaml`
- `Examples/RGB-D/static_plp_baselines/TUM3_point_line.yaml`
- `Examples/RGB-D/static_plp_baselines/TUM3_point_plane.yaml`
- `Examples/RGB-D/static_plp_baselines/TUM3_point_line_plane.yaml`

Experimental PlanarSLAM-style switches are kept off by default in these public configs unless the config name explicitly enables the feature. This baseline does not import PCL, PEAC, g2oAddition, PlanarSLAM `PlaneMatcher`, `Plane3D`, or `VertexPlane`.

## Build

```bash
tar -xf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
chmod +x build.sh
./build.sh
```

Or:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4 --target ORB_SLAM3 rgbd_tum rgbd_tum_headless
```

## Run TUM RGB-D

Download a TUM RGB-D sequence from the public TUM RGB-D dataset site. If the sequence does not include an association file, generate one:

```bash
python3 evaluation/associate.py /path/to/sequence/rgb.txt /path/to/sequence/depth.txt > /path/to/associations.txt
```

Run a static point-line-plane test:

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

Evaluate the output trajectory:

```bash
python3 evaluation/evaluate_tum_metrics.py \
  --groundtruth /path/to/sequence/groundtruth.txt \
  --estimated /tmp/plp_rgbd_slam_near_point_line_plane/CameraTrajectory.txt
```

## Archived Step 57 Result

The static baseline was checked on:

- `rgbd_dataset_freiburg3_structure_notexture_far`
- `rgbd_dataset_freiburg3_structure_notexture_near`

| sequence | config | processed | OK | trajectory frames | ATE RMSE | scaled ATE RMSE | RPE RMSE |
|---|---|---:|---:|---:|---:|---:|---:|
| far | point only | 794 | 254 | 254 | 0.010093751 | 0.008707606 | 0.008861332 |
| far | point line | 794 | 254 | 254 | 0.008016321 | 0.007832679 | 0.008902002 |
| far | point plane | 794 | 794 | 794 | 0.045310833 | 0.031791432 | 0.014767727 |
| far | point line plane | 794 | 794 | 794 | 0.027070962 | 0.015685039 | 0.013202471 |
| near | point only | 1054 | 534 | 534 | 0.023775520 | 0.023759768 | 0.016250694 |
| near | point line | 1054 | 534 | 534 | 0.020192007 | 0.020164132 | 0.015313724 |
| near | point plane | 1054 | 967 | 1053 | 0.776876966 | 0.772944432 | 0.049375411 |
| near | point line plane | 1054 | 956 | 1053 | 0.780689690 | 0.775728049 | 0.053109381 |

Common-tail comparison:

| sequence | config | pose pairs | ATE RMSE | RPE RMSE |
|---|---|---:|---:|---:|
| far | point only | 254 | 0.010093751 | 0.008861332 |
| far | point line | 254 | 0.008016321 | 0.008902002 |
| far | point plane | 254 | 0.033425743 | 0.010638160 |
| far | point line plane | 254 | 0.027934308 | 0.008347029 |
| near | point only | 534 | 0.023775520 | 0.016250694 |
| near | point line | 534 | 0.020192007 | 0.015313724 |
| near | point plane | 534 | 0.586804626 | 0.017735602 |
| near | point line plane | 534 | 0.610776902 | 0.015590347 |

## Interpretation

Lines improved ATE on both low-texture TUM RGB-D sequences.

Planes improved coverage and early initialization, but static plane weighting degraded ATE, especially on `notexture_near`.

This static baseline should be treated as the control group for the next stage: dynamic point-line-plane weighting.
