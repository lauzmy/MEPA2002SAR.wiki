# Bringup — Launch Files

Three launch files live in `src/gregor_bringup/launch/`.

| File | Purpose | Primary use |
|---|---|---|
| `3dMapping.launch.py` | Sim or real, lidar3d + EKF + MOLA-LO | 3D mapping sessions |
| `gregor_real.launch.py` | Real robot, SLAM toolbox + Nav2 + exploration | Autonomous nav sessions |
| `mola_lo.launch.py` | MOLA-LO wrapper (live + offline params) | Imported by 3dMapping |

## 3dMapping.launch.py

The primary launch. Mode (sim/real) is determined by reading `sim:` from `config/IRL/3d_mapping.yaml` at evaluation time — not a runtime ROS parameter.

**Launch arguments:**

| Argument | Default | Effect |
|---|---|---|
| `enable_mola` | `true` | Include `mola_lo.launch.py`. Set `false` to record a bag for later offline processing. |
| `record_bag` | `false` | (Real robot only) record a rosbag. In sim mode, bag recording is always on. |

Source: `src/gregor_bringup/launch/3dMapping.launch.py` lines 59-68.

**Startup sequence:**

```mermaid
sequenceDiagram
    autonumber
    participant L as 3dMapping.launch.py
    participant RSP as robot_state_publisher
    participant SIM as Gazebo + bridge
    participant NODES as lidar3d + EKF + (allocator/ldlidar)
    participant MOLA as mola_lo.launch.py (TimerAction 8s)

    L->>RSP: start immediately
    L->>SIM: start immediately (sim branch)
    L->>NODES: start immediately
    Note over L,MOLA: 8-second delay (MOLA_LO_STARTUP_DELAY_S)
    L->>MOLA: start after 8s
```

<!-- Sources: src/gregor_bringup/launch/3dMapping.launch.py lines 40, 190-195, 264-268 -->

The 8-second delay is documented at [Bringup MolaLo Timing](Bringup-MolaLo-Timing).

**Sim branch** starts: `gz_sim`, `ros_gz_bridge`, `spawn_gregor`, `lidar3d (sim=True)`, `ekf_filter_node`, `rviz2`, `ros2 bag record`, then MOLA-LO after 8 s.

**Real branch** starts: `joint_state_publisher`, `ldlidar`, `lidar3d`, `allocator`, `imu_node`, `ekf_filter_node`, optional `ros2 bag record`, then MOLA-LO after 8 s.

## gregor_real.launch.py

Full real-robot bringup with autonomous navigation. Not used for 3D mapping.

**Launch arguments:**

| Argument | Default | Effect |
|---|---|---|
| `rviz` | `true` | Open RViz |
| `slam` | `true` | Run SLAM toolbox (online async) |
| `nav2` | `true` | Run Nav2 (delayed 5 s for SLAM map) |
| `explore` | `true` | Run explore_lite (delayed 12 s for costmap) |

Source: `src/gregor_bringup/launch/gregor_real.launch.py` lines 27-31.

Nodes launched: `robot_state_publisher`, `joint_state_publisher`, `allocator`, `IMU`, `ldlidar`, `thermal_reading`, `thermal_processing`, `collision_avoidance`, `ekf_filter_node`, `slam_toolbox`, `nav2`, `explore_lite`, `exploration_monitor`, `rviz2`.

## mola_lo.launch.py

Wraps the upstream `mola_lidar_odometry` online launch (`ros2-lidar-odometry.launch.py`) with Gregor-specific env vars and YAML paths so that offline and live modes use the same tuning.

**Launch arguments:**

| Argument | Default | Effect |
|---|---|---|
| `use_sim_time` | `true` | Pass sim time to MOLA |
| `lidar_topic` | `/lidar3d/points` | Input cloud topic |
| `odom_topic` | `/odometry/filtered` | Wheel/EKF odometry |
| `imu_topic` | `/imu` | IMU topic |
| `base_link_frame` | `base_footprint` | REP-105 base frame |
| `use_smoother` | `False` | Use Smoother estimator |
| `with_gui` | `True` | Enable MolaViz GUI |

Source: `src/gregor_bringup/launch/mola_lo.launch.py` lines 49-73.

## Related pages

| Page | Relation |
|---|---|
| [Bringup MolaLo Timing](Bringup-MolaLo-Timing) | why 8-second delay |
| [Bringup MolaLo Frames](Bringup-MolaLo-Frames) | frame arguments |
| [Bringup SimSpawn](Bringup-SimSpawn) | Z=0.05 spawn detail |
| [Bringup Configuration Files](Bringup-Configuration-Files) | YAML config reference |
