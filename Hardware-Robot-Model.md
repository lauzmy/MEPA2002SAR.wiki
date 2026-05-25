# Hardware — Robot Model

Gregor's URDF is a plain (non-xacro) file exported from Fusion 360: `src/gregor_description/urdf/gregor.urdf`. It contains the full kinematic chain, visual meshes, collision geometry, and Gazebo plugin blocks.

## Link tree

```mermaid
graph TD
    BF["base_footprint<br>(URDF root)"]
    BL["base_link<br>joint: xyz=(0,0,0.025) rpy=(0,0,π/2)"]
    UPL["upper_level_link<br>joint: xyz=(0.000154,-0.007561,0.008)"]
    LMNT["lidar_mount_link<br>revolute: axis=(1,0,0) tilt ±45°"]
    LASER["laser<br>joint: xyz=(0,0,0.00615) rpy=(0,0,π)"]
    IMU_L["imu_link<br>joint: xyz=(0,0,0.04035)"]
    CAM["camera_link"]
    THERM["thermal_camera_link"]
    BATT["battery_link"]
    RANGE_F["range_front_link"]
    RANGE_R["range_rear_link"]
    RANGE_L["range_left_link"]
    RANGE_R2["range_right_link"]
    MFL["motor_fl_link"] --> WFL["wheel_fl_link"]
    MFR["motor_fr_link"] --> WFR["wheel_fr_link"]
    MRL["motor_rl_link"] --> WRL["wheel_rl_link"]
    MRR["motor_rr_link"] --> WRR["wheel_rr_link"]

    BF --> BL
    BL --> UPL
    BL --> BATT
    BL --> RANGE_F
    BL --> RANGE_R
    BL --> MFL
    BL --> MFR
    BL --> MRL
    BL --> MRR
    UPL --> LMNT
    LMNT --> LASER
    UPL --> IMU_L
    UPL --> CAM
    UPL --> THERM
    UPL --> RANGE_L
    UPL --> RANGE_R2

    style BF fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style BL fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style UPL fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style LMNT fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style LASER fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style IMU_L fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: src/gregor_description/urdf/gregor.urdf lines 4-451 -->

## Key joints

| Joint | Type | Origin | Notes |
|---|---|---|---|
| `base_footprint_to_base_link` | fixed | xyz=(0,0,0.025) rpy=(0,0,π/2) | 25 mm floor height; 90° yaw aligns Fusion export with ROS REP-103 |
| `Chassie_Rigid-2` | fixed | xyz=(0.000154,-0.007561,0.008) | base_link → upper_level_link |
| `Upper-Level_Revolute-3` | revolute | xyz=(0,0,0.083752) rpy=(0,0,π/2) axis=(1,0,0) | Tilt joint; limits ±45° |
| `LiDAR-Mount_Rigid-4` | fixed | xyz=(0,0,0.00615) rpy=(0,0,π) | laser sits 6.15 mm above hinge, rotated π around Z |
| `Upper-Level_Rigid-7` | fixed | xyz=(0,0,0.04035) | upper_level_link → imu_link |

Source: `src/gregor_description/urdf/gregor.urdf` lines 4-19, 336-364, 375-379.

## base_footprint_to_base_link yaw

The 90° yaw (`rpy=(0,0,1.5708)`) is a mandatory correction. Fusion 360 exports `base_link` with its X axis pointing to the right (from the robot's perspective). ROS REP-103 requires +X forward. Without the 90° correction:
- Wheel joint rotation axes end up along `base_link` +X, causing all wheels to roll along ±Y (strafe axis) instead of ±X
- The MecanumDrive plugin assumes wheels roll along the model-frame X axis — forward commands produce no motion or produce pure rotation

Source: `gregor.urdf` lines 7-18 (full comment).

## Mecanum wheel collision geometry

All four wheels use smooth sphere collisions (not mesh) for the ODE contact model:

```xml
<collision>
    <geometry><sphere radius="0.0375"/></geometry>
</collision>
```

The `fdir1` friction direction vector is expressed in `base_footprint` frame using the `gz:expressed_in` attribute. Type-X mecanum pairing:

| Link | Physical corner | `fdir1` in base_footprint |
|---|---|---|
| `wheel_fl_link` | front-left | (1, -1, 0) |
| `wheel_fr_link` | front-right | (1, 1, 0) |
| `wheel_rl_link` | back-left | (1, 1, 0) |
| `wheel_rr_link` | back-right | (1, -1, 0) |

Source: `gregor.urdf` lines 469-543.

**Important**: wheel collision must be unnamed. The Gazebo URDF→SDF parser only merges the `<gazebo reference=...><surface>` friction block into the collision when the collision uses the default lumped name. A named collision makes the merge fail silently and strafing stops working. Source: `gregor.urdf` lines 188-198.

## Gazebo plugins

| Plugin | Class | Topic |
|---|---|---|
| `gz-sim-mecanum-drive-system` | `MecanumDrive` | `/cmd_vel` → wheels; `/wheel/odometry` out |
| `gz-sim-joint-state-publisher-system` | `JointStatePublisher` | publishes all joint states |
| `gz-sim-joint-position-controller-system` | `JointPositionController` | `/lidar_cmd_pos` → tilt joint (P=80, I=0, D=2) |

Source: `gregor.urdf` lines 623-667.

## Meshes

All meshes are in `src/gregor_description/meshes/`, scale `0.001 0.001 0.001` (Fusion exports in mm, URDF uses metres).

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D Projection](Lidar3D-Projection) | baked kinematic chain from URDF |
| [Bringup MolaLo Frames](Bringup-MolaLo-Frames) | imu_link in the TF chain |
| [Hardware Simulation Assets](Hardware-Simulation-Assets) | sim world that uses this URDF |
