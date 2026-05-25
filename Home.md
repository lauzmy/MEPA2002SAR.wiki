# Gregor — MEPA2002SAR

Gregor is a mecanum-drive search-and-rescue robot that builds 3D maps using a servo-tilted LD06 LiDAR and MOLA-LO. It runs ROS 2 Jazzy inside Docker on a Raspberry Pi with two ESP32 peripherals (motor controller and tilt encoder).

| Capability | Implementation |
|---|---|
| Omnidirectional drive | 4-wheel mecanum, `allocator.py` → UART → ESP32 |
| 3D point cloud | Tilting LD06 → `lidar3d.py` → PointCloud2 in `base_link` |
| SLAM | MOLA-LO ICP odometry + robot_localization EKF |
| Object detection | YOLO via GStreamer camera |
| Thermal sensing | MLX90640 via I²C |
| Simulation | Gazebo Harmonic SDF world with full sensor simulation |

## Quick navigation

| I want to… | Go to |
|---|---|
| Build and run for the first time | [Setup](Setup) |
| Understand the package layout | [Workspace Layout](Workspace-Layout) |
| See the node graph | [System Overview](System-Overview) |
| Understand how 3D clouds are built | [Lidar3D Overview](Lidar3D-Overview) |
| Run offline MOLA mapping on a bag | [MOLA-LO Offline Mapping](MolaLo-Offline-Mapping) |
| Flash firmware | [Hardware Firmware](Hardware-Firmware) |
| Contribute code | [Development Guide](Development-Guide) |

## Source

Source lives in `MEPA2002SAR/`. Comments with `# See wiki: <Page>` in `src/gregor_application/nodes/` and `src/gregor_bringup/` breadcrumb to this wiki. The coding standard is at `docs/style-guide.md`.
