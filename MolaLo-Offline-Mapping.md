# MOLA-LO — Offline Mapping

`mola-map.sh` replays a recorded rosbag through MOLA-LO offline, producing a `.simplemap` file for post-processing with `mola-map-gui` or `mola_lo_gui`.

Source: `src/gregor_bringup/scripts/mola-map.sh`.

## Usage

```bash
# Run on a specific bag
./mola-map.sh /path/to/bag

# Run on a specific bag (headless, no GUI)
./mola-map.sh --noviz /path/to/bag

# Run on the most recently modified bag in ~/ros2_ws/rosbags/
./mola-map.sh --latest

# Headless + latest
./mola-map.sh --noviz --latest

# Pass extra mola-cli args (e.g. slow replay for debugging)
./mola-map.sh --noviz /path/to/bag MOLA_TIME_WARP=0.5
```

Source: `mola-map.sh` lines 22-26.

## What it does

```mermaid
flowchart LR
    BAG["rosbag2 (.mcap<br>or split dir)"]
    SH["mola-map.sh"]
    SYS["mola_system.yaml<br>or mola_system_noviz.yaml"]
    MOLA["mola-cli"]
    SM[".simplemap output"]

    BAG -->|MOLA_INPUT_ROSBAG2| SH
    SH -->|resolves paths + sets env vars| SYS
    SH -->|exec| MOLA
    MOLA --> SM

    style BAG fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style SH fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style SYS fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style MOLA fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style SM fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
```

<!-- Sources: src/gregor_bringup/scripts/mola-map.sh lines 80-197 -->

1. Resolves `mola_lidar_odometry` install path via `ros2 pkg prefix`. Source: `mola-map.sh` lines 82-87.
2. Sets `MOLA_ODOMETRY_PIPELINE_YAML` to `lidar3d-default.yaml` (see [MolaLo Pipelines](MolaLo-Pipelines)).
3. Selects state estimator YAML based on `MOLA_STATE_ESTIMATOR` env var. Default is Simple (see [MolaLo Smoother-vs-Simple](MolaLo-Smoother-vs-Simple)).
4. Derives simplemap output path from bag name: `<bag_dir>/<bag_name>.simplemap`. Source: `mola-map.sh` lines 111-113.
5. Prints a configuration banner and exec's `mola-cli`.

## `--noviz` vs without

| Mode | System YAML | Difference |
|---|---|---|
| default | `mola_system.yaml` | includes `mola::MolaViz` module for 3D GUI |
| `--noviz` | `mola_system_noviz.yaml` | MolaViz module absent; runs headless |

Use `--noviz` in CI, on the robot, or when GUI render crashes need to be isolated from pipeline crashes. Source: `mola-map.sh` lines 70-73.

## `--latest` shorthand

Finds the most recently modified directory or `.mcap` file under `ROSBAGS_DIR` (default `~/ros2_ws/rosbags/`). Source: `mola-map.sh` lines 43-55.

## Key environment overrides

| Variable | Default | Effect |
|---|---|---|
| `ROSBAGS_DIR` | `~/ros2_ws/rosbags` | Where `--latest` searches |
| `MOLA_LIDAR_TOPIC` | `/lidar3d/points` | Input cloud topic |
| `MOLA_ODOMETRY_TOPIC` | `/odometry/filtered` | Wheel/EKF odometry topic |
| `MOLA_STATE_ESTIMATOR` | `...StateEstimationSimple` | State estimator C++ class |
| `MOLA_SIMPLEMAP_OUTPUT` | `<bag>.simplemap` | Output path; `''` disables auto-save |
| `MOLA_TIME_WARP` | `1.0` | Replay speed multiplier |

Source: `mola-map.sh` lines 131-163.

## Simplemap auto-save warning

If `MOLA_GENERATE_SIMPLEMAP` is not `true`, or `MOLA_SIMPLEMAP_OUTPUT` is empty, the script prints a warning that the simplemap will **not** be saved automatically and the user must press "Save Simple Map" in the GUI after replay finishes. Source: `mola-map.sh` lines 189-195.

## Required bag topics

The bag must contain:
- `/lidar3d/points` — PointCloud2 from `lidar3d`
- `/odometry/filtered` — EKF-fused odometry (or `/wheel/odometry`)
- `/tf` and `/tf_static` — TF tree

The `3dMapping.launch.py` bag recorder captures exactly these (plus `/imu/data`). Source: `src/gregor_bringup/launch/3dMapping.launch.py` lines 44-52.

## Related pages

| Page | Relation |
|---|---|
| [MolaLo Smoother-vs-Simple](MolaLo-Smoother-vs-Simple) | which state estimator to use |
| [MolaLo Pipelines](MolaLo-Pipelines) | lidar3d-default vs GICP-twist |
| [MolaLo SparseLD06 Tuning](MolaLo-SparseLD06-Tuning) | env vars for LD06-specific tuning |
| [MolaLo Frames](MolaLo-Frames) | why base_footprint is used as base_link_frame |
| [Bringup Launch Files](Bringup-Launch-Files) | how the bag is recorded |
