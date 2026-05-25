# MOLA-LO — StateEstimator Simple

The Simple state estimator uses a constant-velocity kinematic model and a relative-pose prior from wheel odometry. No sliding window.

Source: `src/gregor_bringup/scripts/state-estimation-simple.yaml`.

## Parameters

```yaml
params:
  max_time_to_use_velocity_model: ${MOLA_MAX_TIME_TO_USE_VELOCITY_MODEL|0.75}  # [s]

  sigma_random_walk_acceleration_linear:  0.5    # [m/s²]
  sigma_random_walk_acceleration_angular: 0.25   # [rad/s²]

  sigma_relative_pose_linear:  0.20   # [m]
  sigma_relative_pose_angular: 0.03   # [rad]

  sigma_imu_angular_velocity: 0.05    # unused — no IMU registered

  enforce_planar_motion: true

  do_process_imu_labels: __none__
```

Source: `state-estimation-simple.yaml` lines 5-27.

## Tightened angular random walk

Upstream default for `sigma_random_walk_acceleration_angular` is 1.0 rad/s². Gregor uses 0.25. The comment in the YAML:

> Angular tightened from upstream 1.0 → 0.25 rad/s² (see wiki: MolaLo/StateEstimator-Simple).

At 0.25 rad/s², the velocity model predicts angular acceleration noise of ±0.25 rad/s² — about ±14°/s². A mecanum robot at <0.5 m/s indoors does not produce angular accelerations above 2–3°/s² in normal operation. The tighter prior prevents the estimator from accumulating phantom yaw velocity during ICP-weak steps (sparse corridor, no perpendicular walls), where the solver might otherwise explain the cloud residuals as rotation. Source: `state-estimation-simple.yaml` lines 9-11.

## Angular relative-pose sigma (0.03 rad)

See [MolaLo SparseLD06 Tuning](MolaLo-SparseLD06-Tuning) for the full rationale. 0.03 rad ≈ 1.7°, matching the EKF yaw accuracy over a 0.5 s sweep.

## `enforce_planar_motion`

Pins z, pitch, roll to 0 (indoor flat floor assumption). Applied after ICP, keeping the published trajectory in the ground plane even if ICP sees a slight vertical shift from beam density asymmetry.

## `do_process_imu_labels: __none__`

No IMU sensor is registered with MOLA. See [MolaLo IMU Config](MolaLo-IMU-Config).

## Related pages

| Page | Relation |
|---|---|
| [MolaLo Smoother-vs-Simple](MolaLo-Smoother-vs-Simple) | why Simple is the default |
| [MolaLo SparseLD06 Tuning](MolaLo-SparseLD06-Tuning) | full rationale for 0.03 rad sigma |
| [MolaLo IMU Config](MolaLo-IMU-Config) | why IMU is not registered |
