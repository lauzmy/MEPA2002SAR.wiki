# LidarLeveler — Design

`lidar_leveler` subscribes to `/lidar3d/points` and republishes two variants: one rotated to gravity-level using the latest IMU orientation, and one unrotated (identity rotation, for debugging/comparison).

Source: `src/gregor_application/nodes/lidar_leveler.py` — module docstring line 2.

## Why leveling is needed

The LD06 LiDAR tilts on a servo. When Gregor is on a slope or the chassis rolls slightly, the `base_link` frame is tilted relative to gravity. MOLA-LO's ICP solver needs a consistent gravity direction across sweeps to build a planar map. Without leveling, each sweep is rotated by the chassis roll/pitch, and the accumulated map tilts progressively over time.

`lidar_leveler` applies `Rx(-roll) · Ry(-pitch)` to all XYZ points, rotating them into a frame where gravity is along -Z. This is the minimal correction needed — yaw is discarded because MOLA-LO estimates it from the lidar data.

Source: `lidar_leveler.py` lines 23-29:
```python
def _level_rotation(roll: float, pitch: float) -> np.ndarray:
    # Sends the gravity vector to -Z. Equivalent to Rx(-roll) · Ry(-pitch).
    cr, sr = math.cos(-roll), math.sin(-roll)
    cp, sp = math.cos(-pitch), math.sin(-pitch)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    return Rx @ Ry
```

## Two variants

| Output topic | What it is | When useful |
|---|---|---|
| `/lidar3d/points_level_imu` | IMU-leveled cloud | Production: fed to MOLA-LO |
| `/lidar3d/points_level_zero` | Unmodified passthrough | Debugging: compare map tilt with/without leveling |

Both are published by default (`publish_imu: true`, `publish_zero: true`). The zero variant is a pure passthrough — no rotation computation. Source: `lidar_leveler.py` lines 105-107.

## IMU staleness check

The IMU sample is accepted only if `abs(cloud_stamp - imu_stamp) <= imu_max_age_s` (default 0.25 s). If the IMU is stale, the cloud is dropped from the IMU-leveled output (the zero-leveled output still publishes). A 5-second stats timer makes stale drops visible in the log. Source: `lidar_leveler.py` lines 118-121.

## Thread safety

The IMU state `(roll, pitch, stamp_ns)` is stored as a tuple that is atomically rebound on each `_on_imu` call. Python's GIL guarantees that a reference read in `_on_cloud` is either the old or new tuple — never a partially written one. No lock is needed. Source: `lidar_leveler.py` lines 54-56.

## Node graph

```mermaid
graph LR
    IMU["/imu/data<br>Imu 50 Hz"]
    L3D["/lidar3d/points<br>PointCloud2"]
    LEV["lidar_leveler"]
    OUT_IMU["/lidar3d/points_level_imu"]
    OUT_ZERO["/lidar3d/points_level_zero"]

    IMU -->|"_on_imu: store (roll,pitch,stamp)"| LEV
    L3D -->|"_on_cloud"| LEV
    LEV --> OUT_IMU
    LEV --> OUT_ZERO

    style IMU fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style L3D fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style LEV fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style OUT_IMU fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style OUT_ZERO fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: src/gregor_application/nodes/lidar_leveler.py lines 32-90 -->

## Related pages

| Page | Relation |
|---|---|
| [LidarLeveler PointCloud Layout](LidarLeveler-PointCloud-Layout) | how the byte buffer is rotated in-place |
| [IMU Gravity Correction](IMU-Gravity-Correction) | why raw accel is published |
| [Lidar3D Overview](Lidar3D-Overview) | upstream cloud source |
| [MolaLo IMU Config](MolaLo-IMU-Config) | MOLA-LO gravity correction path |
