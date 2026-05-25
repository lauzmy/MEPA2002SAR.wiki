# Allocator — EKF Tuning

Mecanum wheel odometry has high uncertainty in the lateral (`vy`) and yaw-rate (`wz`) axes because the rollers slip freely in those directions. The covariance values published with `/wheel/odometry` reflect this asymmetry, and `ekf_imu.yaml` exploits it by trusting IMU yaw rate over wheel odometry for heading.

Source: `src/gregor_application/nodes/allocator.py` lines 41-43.

## Covariance values

```python
ODOM_POSE_COVARIANCE_DIAG = (0.01, 0.01, 0.01, 0.01, 0.01, 0.01)
ODOM_TWIST_COVARIANCE_DIAG = (0.01, 0.20, 0.01, 0.01, 0.01, 0.50)
```

Source: `allocator.py` lines 42-43. Comment at line 41: `# See wiki: Allocator/EKF-Tuning for why vy and vyaw are high on a mecanum platform.`

| Diagonal index | Axis | Value | Reason |
|---|---|---|---|
| Twist[0] | `vx` | 0.01 | Forward motion is well-constrained by motor RPM |
| Twist[1] | `vy` | **0.20** | Lateral rollers slip; vy is noisy |
| Twist[5] | `vyaw` | **0.50** | Yaw from 4 independent wheels accumulates error fast |

The high `vy` and `vyaw` uncertainty tells the EKF to down-weight wheel odometry in those axes and rely more on IMU-integrated angular velocity.

## EKF configuration

`ekf_imu.yaml` uses only the IMU's yaw rate (`Vroll, Vpitch, Vyaw` row, third value = `true`):

```yaml
imu0_config: [false, false, false,
              false, false, false,
              false, false, false,
              false, false, true,   # ← Vyaw from gyro
              false, false, false]
```

Source: `src/gregor_bringup/config/IRL/ekf_imu.yaml` lines 26-32. Absolute orientation from the IMU compass (`Roll, Pitch, Yaw` row) is disabled due to magnetic noise.

Wheel odometry contributes only `vx` and `vy` (velocity, not position):

```yaml
odom0_config: [false, false, false,
               false, false, false,
               true,  true,  false,  # ← Vx, Vy
               false, false, false,
               false, false, false]
```

Source: `ekf_imu.yaml` lines 17-21.

## Consequence for MOLA-LO

MOLA-LO receives `/odometry/filtered` (EKF output), not raw wheel odometry. The EKF fusion means the odometry prior fed into MOLA has better heading accuracy than raw mecanum odometry would provide, which reduces ICP drift during fast turns.

## Related pages

| Page | Relation |
|---|---|
| [Allocator Kinematics](Allocator-Kinematics) | FK math that produces the raw vy/wz |
| [Bringup Configuration Files](Bringup-Configuration-Files) | ekf_imu.yaml location and context |
| [MolaLo IMU Config](MolaLo-IMU-Config) | how MOLA uses the EKF output |
