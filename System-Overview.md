# System Overview

Gregor's runtime graph splits into four concern groups: sensor acquisition, 3D cloud building, state estimation, and perception/autonomy. This page documents the real-robot graph; the simulation graph is identical except `ldlidar` is replaced by Gazebo's `gpu_lidar` bridge and the tilt encoder UART is replaced by the Gazebo joint state bridge.

## Node graph

```mermaid
graph TB
    subgraph Sensors["Sensor Layer"]
        LDLIDAR["ldlidar<br>/scan"]
        IMU["IMU (BNO085)<br>/imu/data"]
        ENC["encoder ESP32<br>UART /dev/ttyAMA1"]
    end

    subgraph Cloud["3D Cloud Building"]
        L3D["lidar3d<br>/lidar3d/points"]
        LEV["lidar_leveler<br>/lidar3d/points_level_imu"]
    end

    subgraph StateEst["State Estimation"]
        EKF["ekf_filter_node<br>/odometry/filtered"]
        RSP["robot_state_publisher<br>/tf"]
        MOLA["mola_lidar_odometry<br>map→odom TF"]
    end

    subgraph Drive["Drive + Autonomy"]
        ALLOC["allocator<br>/wheel/odometry"]
        COL["collision_avoidance"]
        YOLO["YOLO_gstreamer<br>/yolo_coco/debug_image"]
        THERM["thermal_reading + processing"]
        EXPLR["exploration_monitor"]
    end

    LDLIDAR -->|LaserScan| L3D
    ENC -->|UART angle| L3D
    L3D -->|PointCloud2| LEV
    IMU -->|Imu| LEV
    IMU -->|Imu| EKF
    ALLOC -->|Odometry /wheel/odometry| EKF
    EKF -->|Odometry /odometry/filtered| MOLA
    LEV -->|PointCloud2 leveled| MOLA
    RSP -->|TF| MOLA
    MOLA -->|map→odom TF| RSP

    style LDLIDAR fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style IMU fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style ENC fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style L3D fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style LEV fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style EKF fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style RSP fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style MOLA fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style ALLOC fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style COL fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style YOLO fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style THERM fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style EXPLR fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: src/gregor_bringup/launch/3dMapping.launch.py, src/gregor_application/nodes/lidar3d.py, src/gregor_application/nodes/allocator.py, src/gregor_application/nodes/lidar_leveler.py, src/gregor_bringup/launch/mola_lo.launch.py -->

## TF tree

```mermaid
graph TD
    MAP["map"]
    ODOM["odom"]
    BFOOT["base_footprint"]
    BLINK["base_link"]
    UPL["upper_level_link"]
    LMNT["lidar_mount_link"]
    LASER["laser"]
    IMU_L["imu_link"]
    CAM["camera_link"]
    THERMAL["thermal_camera_link"]

    MAP -->|"MOLA-LO BridgeROS2"| ODOM
    ODOM -->|"EKF (robot_localization)"| BFOOT
    BFOOT -->|"RSP static joint xyz=(0,0,0.025) rpy=(0,0,π/2)"| BLINK
    BLINK -->|"RSP static"| UPL
    UPL -->|"RSP revolute (tilt angle)"| LMNT
    LMNT -->|"RSP static"| LASER
    UPL -->|"RSP static"| IMU_L
    UPL -->|"RSP static"| CAM
    UPL -->|"RSP static"| THERMAL

    style MAP fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style ODOM fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style BFOOT fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style BLINK fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style UPL fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style LMNT fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style LASER fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style IMU_L fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style CAM fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style THERMAL fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: src/gregor_description/urdf/gregor.urdf lines 4-22, src/gregor_bringup/launch/mola_lo.launch.py lines 150-160 -->

The `base_footprint→base_link` static joint has `xyz=(0,0,0.025)` and `rpy=(0,0,π/2)`. The 90° yaw is required because the Fusion-exported `base_link` is rotated relative to ROS REP-103 (+X forward). Without it the mecanum plugin's IK matrix is rotated 90° from reality. Source: `src/gregor_description/urdf/gregor.urdf` lines 5-19.

## Data flow — 3D mapping

```mermaid
sequenceDiagram
    autonumber
    participant LD06 as LD06 LiDAR
    participant L3D as lidar3d
    participant ENC as Encoder ESP32
    participant LEV as lidar_leveler
    participant IMU as IMU
    participant EKF as EKF
    participant MOLA as MOLA-LO

    LD06->>L3D: LaserScan /scan (10 Hz)
    ENC->>L3D: UART tilt angle (200 Hz)
    L3D->>L3D: interpolate tilt, project beams to base_link
    L3D->>LEV: PointCloud2 /lidar3d/points (2 Hz)
    IMU->>LEV: Imu /imu/data (50 Hz)
    LEV->>MOLA: PointCloud2 leveled (2 Hz)
    IMU->>EKF: Imu (50 Hz)
    EKF->>MOLA: Odometry /odometry/filtered (15 Hz)
    MOLA->>MOLA: ICP alignment
    MOLA-->>EKF: map→odom TF
```

<!-- Sources: src/gregor_bringup/launch/3dMapping.launch.py, src/gregor_application/nodes/lidar3d.py lines 444-506 -->

## Key topics

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/scan` | `LaserScan` | `ldlidar` | `lidar3d` |
| `/lidar3d/points` | `PointCloud2` | `lidar3d` | `lidar_leveler`, MOLA (via leveler) |
| `/lidar3d/points_level_imu` | `PointCloud2` | `lidar_leveler` | MOLA-LO |
| `/imu/data` | `Imu` | `IMU` | `lidar_leveler`, `ekf_filter_node` |
| `/wheel/odometry` | `Odometry` | `allocator` | `ekf_filter_node` |
| `/odometry/filtered` | `Odometry` | `ekf_filter_node` | MOLA-LO |
| `/cmd_vel` | `Twist` | telop / Nav2 | `allocator` |
| `/lidar_cmd_pos` | `Float64` | `lidar3d` | Gazebo joint controller / PWM |

## Related pages

| Page | Relation |
|---|---|
| [Packages](Packages) | per-package role |
| [Lidar3D Overview](Lidar3D-Overview) | how 3D clouds are built |
| [LidarLeveler Design](LidarLeveler-Design) | why leveling exists |
| [Bringup Launch Files](Bringup-Launch-Files) | launch sequencing |
| [Hardware Robot Model](Hardware-Robot-Model) | URDF link/joint detail |
