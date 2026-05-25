# MOLA-LO — IMU Config

The IMU is intentionally not registered as a MOLA sensor input in the offline pipeline. The EKF pre-fuses IMU angular velocity with wheel odometry and feeds the result to MOLA-LO as an odometry prior.

Source: `src/gregor_bringup/scripts/mola-map.sh` line 153 comment: `# --- IMU intentionally not registered as a MOLA sensor. See wiki: MolaLo/IMU-Config. ---`

## Offline pipeline (mola-map.sh)

```bash
export MOLA_NAVSTATE_IMU_SENSOR_NAME="${MOLA_NAVSTATE_IMU_SENSOR_NAME:-__none__}"
export MOLA_IMU_GRAVITY_CORRECTION="${MOLA_IMU_GRAVITY_CORRECTION:-false}"
```

Source: `mola-map.sh` lines 153-154.

Setting `MOLA_NAVSTATE_IMU_SENSOR_NAME=__none__` tells MOLA's state estimator to ignore any IMU measurements in the bag. Setting `MOLA_IMU_GRAVITY_CORRECTION=false` disables the gravity constraint in the ICP solver.

**Why?** The bag contains `/imu/data` but the EKF-fused `/odometry/filtered` already incorporates the IMU yaw rate. If MOLA also received raw IMU data, it would double-count the angular velocity — the yaw prior from odometry and the IMU integration would conflict, producing oscillating yaw estimates.

## Live pipeline (mola_lo.launch.py)

The live launch takes a different approach: it enables `imu_gravity_correction: True` but keeps the IMU out of MOLA's state estimator:

```python
SetEnvironmentVariable('MOLA_IMU_GRAVITY_SIGMA_DEG', '0.5'),
...
'imu_gravity_correction':      'True',
'ignore_imu_pose_from_tf':     'false',
```

Source: `src/gregor_bringup/launch/mola_lo.launch.py` lines 128, 213, 225.

The `imu_gravity_correction` feature uses raw accelerometer data only to constrain ICP roll/pitch (not for yaw or velocity). It reads from the IMU topic as a measurement input but does not register the IMU as a full state-estimator sensor. So the double-counting problem does not apply here.

## EKF configuration

The EKF (`ekf_imu.yaml`) uses only the IMU gyro yaw rate — not orientation or linear acceleration:

```yaml
imu0_config: [..., false, false, true, ...]  # only Vyaw is on
```

Source: `src/gregor_bringup/config/IRL/ekf_imu.yaml` lines 26-32. This minimal fusion gives MOLA-LO a clean, IMU-stabilised yaw prior through `/odometry/filtered` without the EKF accumulating drift from integration of 6-DOF IMU data.

## Summary diagram

```mermaid
graph LR
    IMU_RAW["BNO085<br>/imu/data"]
    EKF["ekf_filter_node<br>/odometry/filtered"]
    MOLA_LIVE["MOLA-LO (live)<br>gravity correction only"]
    MOLA_OFFLINE["MOLA-LO (offline)<br>IMU completely ignored"]
    WHEEL["/wheel/odometry"]

    WHEEL -->|"Vx, Vy"| EKF
    IMU_RAW -->|"Vyaw only"| EKF
    IMU_RAW -->|"raw accel → gravity prior"| MOLA_LIVE
    EKF -->|"odom prior"| MOLA_LIVE
    EKF -->|"odom prior"| MOLA_OFFLINE

    style IMU_RAW fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style EKF fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style MOLA_LIVE fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style MOLA_OFFLINE fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
    style WHEEL fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
```

<!-- Sources: src/gregor_bringup/scripts/mola-map.sh lines 153-154, src/gregor_bringup/launch/mola_lo.launch.py lines 128-225, src/gregor_bringup/config/IRL/ekf_imu.yaml -->

## Related pages

| Page | Relation |
|---|---|
| [IMU Gravity Correction](IMU-Gravity-Correction) | why raw accel is published |
| [Allocator EKF Tuning](Allocator-EKF-Tuning) | EKF configuration detail |
| [MolaLo Offline Mapping](MolaLo-Offline-Mapping) | the offline pipeline context |
