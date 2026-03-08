# ROS2 RTAB-Map TUM Experiments

This repository is for repeatable RTAB-Map experiments on the TUM RGB-D dataset, focused on comparing:

- standalone RTAB-Map runs with `rtabmap-rgbd_dataset`
- ROS 2 RTAB-Map runs driven by a custom TUM dataset feed
- different RTAB-Map parameter profiles on the same dataset

The current experiment flow is:

- `exp2`: `TUM/rgbd_dataset_freiburg1_xyz`
- `exp3`: `TUM/rgbd_dataset_freiburg1_desk`

The CLI can now select the sequence explicitly:

```text
--sequence freiburg1_xyz
--sequence freiburg1_desk
```

## TUM RGB-D Dataset

The TUM RGB-D dataset is an RGB-D benchmark recorded with a Microsoft Kinect. It provides RGB images, depth images, high-accuracy ground-truth trajectories from an external motion-capture system, and Kinect accelerometer data.

For this repository, the important practical properties are:

- RGB and depth are recorded at `30 Hz`
- image resolution is `640 x 480`
- RGB is stored as `8-bit RGB PNG`
- depth is stored as `16-bit PNG`
- RGB and depth are pre-aligned by OpenNI, so pixels correspond one-to-one
- depth uses the scale `5000 = 1 meter`
- depth value `0` means missing / invalid data

| Item | Value |
| ---- | ----- |
| Sensor | Microsoft Kinect |
| RGB format | `640 x 480` 8-bit RGB PNG |
| Depth format | `640 x 480` 16-bit PNG |
| Recording rate | `30 Hz` |
| RGB-depth alignment | Pre-aligned by OpenNI |
| Depth scale | `5000 = 1 m` |
| Invalid depth | `0` |
| Ground truth | External high-precision motion-capture system |
| Extra modality | Kinect accelerometer data |

## Sequence Roles

This repository currently uses two TUM sequences with different purposes.

### `freiburg1_xyz`

`freiburg1_xyz` is the official "first experiments" sequence. TUM recommends starting with it because the motion is relatively small and the sequence only covers a small volume on an office desk.

The official description says the Kinect is moved along all three axes of the world coordinate system. In the benchmark paper, this sequence is described as isolated motions along the coordinate axes. In practice, this makes it a debugging-friendly sequence for validating replay, synchronization, odometry, and overall pipeline plumbing before moving to harder SLAM scenarios.

### `freiburg1_desk`

`freiburg1_desk` is the next step after `xyz`. TUM explicitly recommends trying it once `xyz` works.

The official description says the Kinect is pointed at four desks in a typical office environment and moved around slowly. The download page also states that it covers four tables and contains several loop closures. Compared with `xyz`, this makes `desk` larger, more scene-rich, and more SLAM-like.

### `xyz` vs `desk`

| Aspect | `freiburg1_xyz` | `freiburg1_desk` |
| ---- | ---- | ---- |
| Official role | First experiments | Try after `xyz` works |
| Motion style | Relatively small, isolated axis-aligned motion | Slow multi-view scanning in an office scene |
| Scene coverage | Small volume on one office desk | Four tables in a typical office environment |
| Loop closures | Not positioned as a loop-closure stress test | Explicitly contains several loop closures |
| Typical use in this repo | Validate replay, sync, odometry, pipeline plumbing | Stress front-end, visual odometry, and SLAM stability |
| Duration | `30.4 s` | `98.7 s` |
| Trajectory length | `7.145 m` | `25.91 m` |
| Mean translational speed | `0.2348 m/s` | `0.2625 m/s` |
| Mean angular speed | `8.862 deg/s` | `14.7005 deg/s` |

In one line:

- `freiburg1_xyz`: small, controlled, debugging-friendly baseline
- `freiburg1_desk`: larger, loop-rich, more realistic SLAM sequence

## How To Run The Experiments

### 1. Standalone RTAB-Map

Use this path when you want to run RTAB-Map directly on the dataset without ROS 2.

```bash
cd scripts
uv sync
uv run tum-dataset-rtabmap standalone run --sequence freiburg1_desk --profile default
uv run tum-dataset-rtabmap standalone run --sequence freiburg1_desk --profile feature_type_1_max_features_600
```

### 2. ROS 2 Pipeline

Build the ROS 2 package first:

```bash
colcon build --packages-select tum_dataset_tools
source install/setup.bash
```

Then run the ROS 2 experiment:

```bash
cd scripts
uv sync
uv run tum-dataset-rtabmap ros2 run --sequence freiburg1_desk --profile default
uv run tum-dataset-rtabmap ros2 run --sequence freiburg1_desk --profile feature_type_1_max_features_600
```

For headless runs:

```bash
uv run tum-dataset-rtabmap ros2 run --no-rtabmap-viz --no-rviz
```

For command inspection only:

```bash
uv run tum-dataset-rtabmap ros2 run --dry-run
```

If you prefer a full path instead of a named sequence, use `--dataset /path/to/dataset`.

## Profiles

The current built-in experiment profiles are:

- `default`
- `feature_type_1_max_features_600`
