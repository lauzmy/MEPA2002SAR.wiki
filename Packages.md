# Packages

Six packages live under `src/`. Two are vendored (no changes expected); four are project-owned.

| Package | Type | Role |
|---|---|---|
| `gregor_application` | Python | All application nodes |
| `gregor_bringup` | CMake | Launch files + YAML configs |
| `gregor_description` | CMake | Real-robot URDF + STL meshes |
| `gregor_sim_description` | CMake | Gazebo worlds + sim model assets |
| `m-explore-ros2` | CMake | Vendored frontier exploration |
| `sensors/ldlidar` | CMake | Vendored LD06 C++ driver |

## `gregor_application`

Python nodes installed as console scripts. All nodes live in `src/gregor_application/nodes/`.

| Executable | Source file | Role |
|---|---|---|
| `lidar3d` | `nodes/lidar3d.py` | Tilt sweep + 3D cloud builder |
| `lidar_leveler` | `nodes/lidar_leveler.py` | IMU-level and zero-level cloud variants |
| `allocator` | `nodes/allocator.py` | Mecanum IK, UART to ESP32, wheel odometry |
| `IMU` | `nodes/IMU.py` | BNO085 I²C driver → `/imu/data` |
| `YOLO_gstreamer` | `nodes/YOLO_gstreamer.py` | GStreamer + YOLO → `/yolo_coco/debug_image` |
| `thermal_reading` | `nodes/thermal_reading.py` | MLX90640 I²C reader |
| `thermal_processing` | `nodes/thermal_processing.py` | Thermal image processor |
| `collision_avoidance` | `nodes/collision_avoidance.py` | Range sensor stop logic |
| `exploration_monitor` | `nodes/exploration_monitor.py` | Idle-detection + map push |

## `gregor_bringup`

| Subdirectory | Contents |
|---|---|
| `launch/` | `3dMapping.launch.py`, `gregor_real.launch.py`, `mola_lo.launch.py` |
| `config/IRL/` | `3d_mapping.yaml`, `ekf_imu.yaml`, `mapper_params_online_async.yaml`, `nav2_params_smac2D.yaml`, `nav2_params_smacHybrid.yaml`, `explore.yaml` |
| `config/sim/` | `3d_mapping_bridge.yaml`, `ekf.yaml`, `explore.yaml`, `mapper_params_online_async.yaml`, `nav2_params_smac2D.yaml`, `nav2_params_protomota.yaml`, `ros_gz_bridge.yaml` |
| `config/` | `3d_mapping.rviz`, `test_robot.rviz` |
| `scripts/` | `mola-map.sh`, `mola_system.yaml`, `mola_system_noviz.yaml`, `state-estimation-simple.yaml`, `state-estimation-smoother.yaml`, `filter-pipeline.yaml` |

The `config/IRL/` vs `config/sim/` split mirrors the `sim:` flag in `3d_mapping.yaml`. Source: `src/gregor_bringup/launch/3dMapping.launch.py` lines 162-168.

## `gregor_description`

Contains the CAD-exported URDF (`urdf/gregor.urdf`) and STL meshes (`meshes/`). No xacro — the export from Fusion 360 was done directly to plain URDF. The real-robot launch reads the file at launch time and passes the raw string to `robot_state_publisher`.

Meshes: `Chassie.stl`, `Upper-Level.stl`, `LiDAR-Mount.stl`, `LD06_LiDAR.stl`, `IMU.stl`, `RGB-Camera.stl`, `Thermal-camera.stl`, `Battery.stl`, `Motor-{FL,FR,RL,RR}.stl`, `Mecanum-wheel-{FL,FR,RL,RR}.stl`, `Avstands-sensor-{fremme,bak,venstre,hoyre}.stl`.

## `gregor_sim_description`

Merged from former `ros_gz_description` + `ros_gz_example_gazebo` during the 2026-05 restructure. Source: `docs/restructure-spec.md`.

Contains:
- `worlds/test_xacro.sdf.xacro` — the Gazebo arena
- `models/` — sim model assets
- Environment hook (`gregor_sim_description.{sh,dsv}.in`) that exports both `models/` and `worlds/` on `GZ_SIM_RESOURCE_PATH`

The C++ plugin scaffolding (`BasicSystem.cc`, `FullSystem.cc`) from the former `ros_gz_example_gazebo` was dropped — the test world does not load them.

## `sensors/ldlidar`

Vendored. Publishes `sensor_msgs/LaserScan` on `/scan` from a serial LD06. Default baud 230400; `3dMapping.launch.py` sets `serial_port: /dev/ttyAMA0` and `lidar_type: LD06` via `config/IRL/3d_mapping.yaml`.

## Related pages

| Page | Relation |
|---|---|
| [Workspace Layout](Workspace-Layout) | directory tree |
| [System Overview](System-Overview) | runtime node graph |
| [Bringup Configuration Files](Bringup-Configuration-Files) | YAML reference |
| [Hardware Robot Model](Hardware-Robot-Model) | URDF detail |
