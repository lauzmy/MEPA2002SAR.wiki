# Workspace Layout

Post-restructure layout. Old `ros_gz_*` names were replaced in 2026-05. See `docs/restructure-spec.md` for the rename rationale.

```
MEPA2002SAR/
├── Dockerfile                # ROS 2 Jazzy image; DESKTOP=1 adds a desktop layer
├── Makefile                  # build / up / shell / x11 / ros_build targets
├── compose.yml               # container runtime
├── src/
│   ├── gregor_application/   # all Python ROS nodes
│   ├── gregor_bringup/       # launch files + YAML configs
│   ├── gregor_description/   # real-robot URDF + STL meshes
│   ├── gregor_sim_description/  # Gazebo worlds + sim model assets
│   ├── m-explore-ros2/       # vendored: frontier exploration (explore_lite + map_merge)
│   └── sensors/ldlidar/      # vendored: LD06 LiDAR driver (C++)
├── hardware/
│   ├── firmware/
│   │   ├── motor_controller/ # ESP32 motor PWM + UART bridge
│   │   └── encoder/          # ESP32 tilt potentiometer reader
│   └── electronics/          # KiCad 8 PCB project
└── docs/
    ├── style-guide.md        # coding standard (one-line comments, parameters vs constants)
    ├── cleanup-spec.md       # 2026-05 style-pass record
    └── restructure-spec.md   # 2026-05 rename record
```

Source: `README.md` and `docs/restructure-spec.md`.

## Package map

| Package | Path | Role |
|---|---|---|
| `gregor_application` | `src/gregor_application/` | Python nodes: `lidar3d`, `lidar_leveler`, `allocator`, `IMU`, `YOLO_gstreamer`, `thermal_reading`, `thermal_processing`, `collision_avoidance`, `exploration_monitor` |
| `gregor_bringup` | `src/gregor_bringup/` | Launch files (`3dMapping`, `gregor_real`, `mola_lo`) + YAML configs |
| `gregor_description` | `src/gregor_description/` | `gregor.urdf` (CAD-exported) + STL meshes |
| `gregor_sim_description` | `src/gregor_sim_description/` | `test_xacro.sdf.xacro` world + sim model assets; merged from former `ros_gz_description` + `ros_gz_example_gazebo` |
| `m-explore-ros2` | `src/m-explore-ros2/` | Vendored frontier exploration |
| `ldlidar` | `src/sensors/ldlidar/` | Vendored LD06 C++ driver |

## Key files

| File | Purpose |
|---|---|
| `src/gregor_bringup/launch/3dMapping.launch.py` | Primary launch: sim or real, lidar3d + EKF + MOLA-LO |
| `src/gregor_bringup/launch/gregor_real.launch.py` | Real robot: SLAM toolbox + Nav2 + exploration |
| `src/gregor_bringup/launch/mola_lo.launch.py` | MOLA-LO wrapper (live + offline params) |
| `src/gregor_bringup/config/IRL/3d_mapping.yaml` | Node params + `sim:` flag |
| `src/gregor_bringup/config/IRL/ekf_imu.yaml` | EKF fusion config (IRL) |
| `src/gregor_bringup/scripts/mola-map.sh` | Offline bag replay through MOLA-LO |
| `src/gregor_bringup/scripts/mola_system.yaml` | MOLA offline system definition |
| `src/gregor_bringup/scripts/state-estimation-simple.yaml` | Simple estimator params |
| `src/gregor_bringup/scripts/state-estimation-smoother.yaml` | Smoother estimator params |
| `src/gregor_description/urdf/gregor.urdf` | Full robot URDF (no xacro) |
| `src/gregor_application/nodes/lidar3d.py` | 3D LiDAR node |
| `src/gregor_application/nodes/allocator.py` | Mecanum IK + UART + odometry |
| `src/gregor_application/nodes/IMU.py` | BNO085 driver |
| `hardware/firmware/motor_controller/motor_controller.ino` | ESP32 motor firmware |
| `hardware/firmware/encoder/encoder.ino` | ESP32 tilt encoder firmware |

## Why `hardware/` is at repo root

The firmware sketches and KiCad files are not ROS packages and have no `package.xml`. Keeping them at the repo root makes them discoverable without polluting `src/` (which `colcon` scans). Source: `docs/restructure-spec.md` "Out of scope but flagged" section.

## Related pages

| Page | Relation |
|---|---|
| [Packages](Packages) | per-package detail |
| [System Overview](System-Overview) | node graph |
| [Development Guide](Development-Guide) | adding nodes, build conventions |
