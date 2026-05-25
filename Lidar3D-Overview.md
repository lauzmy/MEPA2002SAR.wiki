# Lidar3D — Overview

`lidar3d` replaces the former `lidar_sweeper` + `laser_assembler` pair. It combines tilt control, per-beam 3D projection, and sweep accumulation in a single node.

Source: `src/gregor_application/nodes/lidar3d.py` — module docstring line 2.

## What it does

```mermaid
flowchart LR
    LD06["LD06 /scan<br>LaserScan 10 Hz"]
    ENC["Encoder ESP32<br>UART 200 Hz"]
    SERVO["Servo PWM<br>50 Hz hardware PWM"]
    L3D["lidar3d"]
    PC2["PointCloud2<br>/lidar3d/points"]

    LD06 -->|"_on_scan callback"| L3D
    ENC -->|"UartAngleReader thread"| L3D
    L3D -->|"50 Hz tick"| SERVO
    L3D -->|"every publish_period_s"| PC2

    style LD06 fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style ENC fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style SERVO fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style L3D fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style PC2 fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
```

<!-- Sources: src/gregor_application/nodes/lidar3d.py lines 184-244 -->

1. A background `UartAngleReader` thread reads framed 7-byte packets from the encoder ESP32 over `/dev/ttyAMA1` and pushes `(t, angle_rad)` samples into an `AngleHistory` ring buffer. Source: `lidar3d.py` lines 124-181.
2. A 50 Hz timer drives a triangle-wave tilt command via hardware PWM (sysfs `/sys/class/pwm/`) and publishes `Float64` on `/lidar_cmd_pos`. Source: `lidar3d.py` lines 364-370.
3. Each `LaserScan` callback projects valid beams into `base_link` using the interpolated tilt angle for each beam's timestamp, yielding `(x, y, z)` in `base_link`. Projected slices are appended to a deque. Source: `lidar3d.py` lines 407-500.
4. Flush is triggered from within `_on_scan` — not from a separate timer. The deque is snapshot-evicted to the last `sweep_period_s` of beams and assembled into a `PointCloud2`. Source: `lidar3d.py` lines 524-587.

## Sim mode

When `sim: true`, hardware PWM and the UART reader are disabled. Tilt angles come from Gazebo's `/joint_states` bridge (via `_on_joint_state`). Before the first `/joint_states` arrives, the commanded triangle function is used directly so the first scans are not dropped. Source: `lidar3d.py` lines 215-216, 508-521.

## Published PointCloud2 layout

| Field | Offset | Type | Meaning |
|---|---|---|---|
| `x` | 0 | float32 | in `output_frame` (default `base_link`) |
| `y` | 4 | float32 | |
| `z` | 8 | float32 | |
| `intensity` | 12 | float32 | from LaserScan |
| `time` | 16 | float32 | seconds since `sweep_start_s` (non-negative) |
| `ring` | 20 | uint16 | always 0 (single-ring lidar) |
| `_pad` | 22 | uint16 | alignment pad; `point_step = 24` |

`ring` is constant 0 but required — MOLA-LO, FAST-LIO, and LIO-SAM all expect the field. `_pad` ensures `itemsize == point_step = 24`. Omitting it and using `sensor_msgs_py.create_cloud` would derive `row_step` from the 22-byte field list and break consumers. Source: `lidar3d.py` lines 36-53.

## Key parameters

| Parameter | Default | Meaning |
|---|---|---|
| `sim` | `false` | disables UART + hardware PWM |
| `min_angle_deg` | `-30.0` | tilt range lower bound |
| `max_angle_deg` | `30.0` | tilt range upper bound |
| `sweep_period_s` | `0.5` | tilt triangle wave period |
| `publish_period_s` | `0.5` | cloud flush interval |
| `uart_port` | `/dev/ttyAMA1` | encoder ESP32 serial port |
| `output_frame` | `base_link` | PointCloud2 header frame |
| `min_z_m` / `max_z_m` | `±1000.0` | Z cull bounds — see [ZCull](Lidar3D-ZCull) |
| `assumed_scan_period_s` | `0.1` | per-beam timing fallback — see [PerBeamTiming](Lidar3D-PerBeamTiming) |

## Related pages

| Page | Topic |
|---|---|
| [Lidar3D SimClock](Lidar3D-SimClock) | Gazebo clock backward-jump handling |
| [Lidar3D MonotonicStamps](Lidar3D-MonotonicStamps) | why cloud stamps are bumped not dropped |
| [Lidar3D PerBeamTiming](Lidar3D-PerBeamTiming) | three LD06 driver quality tiers |
| [Lidar3D FlushTiming](Lidar3D-FlushTiming) | why flush is scan-driven not timer-driven |
| [Lidar3D SweepWindow](Lidar3D-SweepWindow) | `<=` vs `<` eviction cutoff |
| [Lidar3D ZCull](Lidar3D-ZCull) | tilt-latency artefact suppression |
| [Lidar3D Projection](Lidar3D-Projection) | baked kinematic chain |
| [Lidar3D CloudStamping](Lidar3D-CloudStamping) | sweep_start_s stamp contract |
