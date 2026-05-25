# Bringup — Configuration Files

Config files live under `src/gregor_bringup/config/`. The `IRL/` and `sim/` split mirrors the `sim:` flag in `3d_mapping.yaml`.

## Top-level config

| File | Used by | Key contents |
|---|---|---|
| `config/IRL/3d_mapping.yaml` | `3dMapping.launch.py` | `sim:` flag, all node parameters for IRL |
| `config/3d_mapping.rviz` | `3dMapping.launch.py` | RViz layout for 3D mapping |
| `config/test_robot.rviz` | `gregor_real.launch.py` | RViz layout for real-robot nav |

## IRL configs

| File | Owner node | Key parameters |
|---|---|---|
| `config/IRL/3d_mapping.yaml` | `ldlidar`, `lidar3d` | All node params; `sim: true/false`; sweep angles; UART port |
| `config/IRL/ekf_imu.yaml` | `ekf_filter_node` | Fuses `/wheel/odometry` (Vx,Vy) + `/imu/data` (Vyaw); `two_d_mode: true` |
| `config/IRL/mapper_params_online_async.yaml` | `slam_toolbox` | SLAM toolbox params for real robot |
| `config/IRL/nav2_params_smac2D.yaml` | Nav2 | SmacPlanner2D navigator |
| `config/IRL/nav2_params_smacHybrid.yaml` | Nav2 | SmacPlannerHybrid navigator (alternative) |
| `config/IRL/explore.yaml` | `explore_lite` | Frontier exploration params |

## Sim configs

| File | Owner node | Key parameters |
|---|---|---|
| `config/sim/3d_mapping_bridge.yaml` | `ros_gz_bridge` | ROS ↔ Gazebo topic bridge mappings for 3D mapping |
| `config/sim/ekf.yaml` | `ekf_filter_node` | Fuses Gazebo `/wheel/odometry` (Vx,Vy); no IMU fusion in sim |
| `config/sim/ros_gz_bridge.yaml` | `ros_gz_bridge` | Full bridge config for `gregor_real` sim |
| `config/sim/mapper_params_online_async.yaml` | `slam_toolbox` | SLAM toolbox params for sim |
| `config/sim/nav2_params_smac2D.yaml` | Nav2 | SmacPlanner2D for sim |
| `config/sim/nav2_params_protomota.yaml` | Nav2 | Protomota nav params |
| `config/sim/explore.yaml` | `explore_lite` | Frontier exploration params for sim |

## `3d_mapping.yaml` structure

```yaml
_launch_settings:
  ros__parameters:
    sim: true          # ← read at launch time by 3dMapping.launch.py

ldlidar:
  ros__parameters:
    serial_port: /dev/ttyAMA0
    topic_name: /scan
    lidar_frame: laser
    lidar_type: LD06

lidar3d:
  ros__parameters:
    min_angle_deg: -30.0
    max_angle_deg: 30.0
    sweep_period_s: 0.5
    publish_period_s: 0.5
    uart_port: /dev/ttyAMA1
    uart_baud: 921600
    angle_invert: true
    pwm_chip: 0
    ...
```

Source: `src/gregor_bringup/config/IRL/3d_mapping.yaml`.

The `_launch_settings` key is a convention used only by `3dMapping.launch.py` to extract the `sim:` flag:

```python
use_sim = bool(config.get('_launch_settings', {}).get('ros__parameters', {}).get('sim', False))
```

Source: `src/gregor_bringup/launch/3dMapping.launch.py` line 74.

## `ekf_imu.yaml` key settings

- `two_d_mode: true` — EKF constrains to XY plane (indoor flat floor).
- `odom0_config` — enables Vx, Vy from `/wheel/odometry` only (not position or orientation).
- `imu0_config` — enables only Vyaw from `/imu/data` gyroscope. Absolute orientation disabled due to magnetic interference.

Source: `src/gregor_bringup/config/IRL/ekf_imu.yaml`. See [Allocator EKF Tuning](Allocator-EKF-Tuning) for the reasoning.

## MOLA scripts (not in config/)

The MOLA YAML configs live in `src/gregor_bringup/scripts/` (installed alongside the shell script):

| File | Used by |
|---|---|
| `mola_system.yaml` | `mola-map.sh` (default) |
| `mola_system_noviz.yaml` | `mola-map.sh --noviz` |
| `state-estimation-simple.yaml` | both |
| `state-estimation-smoother.yaml` | both |
| `filter-pipeline.yaml` | referenced from system YAML |

## Related pages

| Page | Relation |
|---|---|
| [Bringup Launch Files](Bringup-Launch-Files) | which launch reads which config |
| [Allocator EKF Tuning](Allocator-EKF-Tuning) | ekf_imu.yaml covariance rationale |
| [MolaLo Offline Mapping](MolaLo-Offline-Mapping) | mola_system.yaml usage |
