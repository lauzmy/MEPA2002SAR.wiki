# MOLA-LO — StateEstimator Smoother

The Smoother YAML adds the `kinematic_model` field that the C++ Smoother class requires but that upstream's example YAML omits.

Source: `src/gregor_bringup/scripts/state-estimation-smoother.yaml`. Header comment: `# Adds the 'kinematic_model' key that the installed C++ smoother requires (upstream YAML omits it).`

## The missing `kinematic_model`

The upstream Smoother example YAML does not include `kinematic_model`. When the C++ Smoother reads its config and does not find `kinematic_model`, it defaults to a non-holonomic model (Tricycle). For a mecanum robot this produces incorrect predictions: the Tricycle model expects `vy=0` and generates corrective forces that fight the real lateral motion.

Adding:

```yaml
kinematic_model: ${MOLA_NAVSTATE_KINEMATIC_MODEL|KinematicModel::ConstantVelocity}
```

Source: `state-estimation-smoother.yaml` line 7.

`KinematicModel::ConstantVelocity` is the correct model for a holonomic platform: it places equal process noise on all velocity components and does not enforce `vy=0`.

## Key parameters

```yaml
params:
  kinematic_model: KinematicModel::ConstantVelocity    # REQUIRED; omitted by upstream example

  enforce_planar_motion: true

  max_time_to_use_velocity_model: 0.75   # [s]
  sliding_window_length: 2.5             # [s]
  time_between_frames_to_warning: 3.0    # [s]

  vehicle_frame_name: base_footprint
  reference_frame_name: map

  sigma_random_walk_acceleration_linear:  1.0     # [m/s²]  (looser than Simple — smoother handles it)
  sigma_random_walk_acceleration_angular: 10.0    # [rad/s²]

  robust_param: 3.0    # Huber-like robust kernel parameter
  max_rmse:     2      # max outlier fraction before solution is discarded
```

Source: `state-estimation-smoother.yaml` lines 5-40.

The Smoother uses looser sigmas than Simple because its sliding-window factor graph provides its own stiffness. Over-tightening sigma values causes numerical ill-conditioning in the graph solver.

## What happens without `kinematic_model`

Without the field, the Smoother silently falls back to Tricycle kinematics. Symptoms on Gregor:
- Lateral commands (`vy != 0`) produce a growing pose offset in the map frame
- The simplemap shows curved paths for straight-line lateral motion
- `forward_ros_tf_odom_to_mola` partially compensates but the factor graph fights the odom prior

This is a silent failure — no error is logged. Check for it by verifying that lateral moves produce straight tracks in the simplemap.

## Related pages

| Page | Relation |
|---|---|
| [MolaLo Smoother-vs-Simple](MolaLo-Smoother-vs-Simple) | Smoother vs Simple choice |
| [Allocator Kinematics](Allocator-Kinematics) | why the robot is holonomic |
