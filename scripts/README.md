## TUM Dataset RTAB-Map Scripts

This directory stays outside the ROS 2 workspace `src/` tree so `colcon` will not try to ingest it.

Use `uv` to manage the environment and run the CLI:

```bash
cd ./scripts
uv sync
uv run tum-dataset-rtabmap --help
```

Examples:

```bash
uv run tum-dataset-rtabmap standalone run --sequence freiburg1_xyz --profile default
uv run tum-dataset-rtabmap ros2 run --sequence freiburg1_xyz --profile default
uv run tum-dataset-rtabmap ros2 run --sequence freiburg1_desk --profile feature_type_1_max_features_600
```

Available named sequences:

```text
freiburg1_xyz
freiburg1_desk
```

You can also bypass `--sequence` and pass a full dataset path with `--dataset`.

The ROS 2 command enables `rtabmap_viz` and `rviz` by default.
For headless runs, disable them explicitly:

```bash
uv run tum-dataset-rtabmap ros2 run --no-rtabmap-viz --no-rviz
```
