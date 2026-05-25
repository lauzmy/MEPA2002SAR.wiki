# MOLA-LO — SparseLD06 Tuning

The LD06 is a single-ring 2D LiDAR. After the tilt-sweep accumulation by `lidar3d`, each cloud has ~450 points/revolution × (sweep_period_s / revolution_period) ≈ 450 × 5 = ~2250 points — sparse compared to a 32-beam lidar. Several MOLA-LO parameters need tuning for this density.

Source: `src/gregor_bringup/scripts/mola-map.sh` lines 158-163. Comments: `# Sparse single-LD06 indoor mapping tuning. See wiki: MolaLo/SparseLD06-Tuning.`

## Key parameters

| Variable | Default in mola-map.sh | Reason |
|---|---|---|
| `MOLA_SIMPLEMAP_MIN_XYZ` | `0.3` | Keyframe every ~30 cm; denser than upstream default because LD06 scans are sparse and more keyframes improve overlap |
| `MOLA_SIMPLEMAP_MIN_ROT` | `1` | Keyframe per ~1° of rotation |
| `MOLA_MINIMUM_ICP_QUALITY` | `0.40` | Upstream default is higher; lowered because sparse LD06 clouds yield lower absolute quality scores even on well-aligned consecutive scans |
| `MOLA_CLOUD_DECIMATION_VOXEL_SIZE` | `0.08` | 8 cm voxel — coarser than a 64-beam lidar would need (3-5 cm), fine enough for LD06 range noise (~1 cm) |
| `MOLA_NAVSTATE_SIGMA_REL_POSE_ANG` | `0.03` | Angular sigma for the relative-pose prior. Discussed below. |

Source: `mola-map.sh` lines 158-163.

## Angular sigma: why 0.03 rad

The relative-pose angular sigma (`sigma_relative_pose_angular: 0.03` in `state-estimation-simple.yaml`) tightens the wheel-odometry angular prior fed into the ICP solver.

The LD06 is a 2D ring tilted at most ±30°. A single sweep cloud provides poor constraint on yaw: the geometry inside one cloud at short indoor range (1–3 m) collapses the ICP Jacobian in the yaw direction. Without a tight angular prior, the solver walks yaw to satisfy range residuals, producing a slow yaw drift visible as curved straight walls.

At 0.03 rad (~1.7°), the prior says "trust the wheel odometry's yaw change to ±1.7°", which is approximately the EKF angular accuracy over a 0.5 s sweep at walking speed. This suppresses the ICP yaw walk without over-constraining the solver during genuine turns.

Source: `src/gregor_bringup/scripts/state-estimation-simple.yaml` lines 14-16.

## ICP quality debug log

`MOLA_WRITE_DEBUG_ICP_LOG_IF_QUALITY_UNDER: 0.45` — MOLA writes a per-step ICP debug log for any step where quality falls below 0.45. Useful for diagnosing featureless corridors or partial LD06 occlusion. Source: `mola-map.sh` line 163.

## Live vs offline differences

In the live launch (`mola_lo.launch.py`), the equivalent tuning is set via env vars in `SetEnvironmentVariable` blocks and launch arguments (`forward_ros_tf_odom_to_mola`, `enforce_planar_motion`, `imu_gravity_correction`). The offline `mola-map.sh` script omits IMU gravity correction because the bag was recorded without a live IMU stream being routed through MOLA. See [MolaLo IMU Config](MolaLo-IMU-Config).

## Related pages

| Page | Relation |
|---|---|
| [MolaLo StateEstimator Simple](MolaLo-StateEstimator-Simple) | sigma values in the Simple YAML |
| [MolaLo Offline Mapping](MolaLo-Offline-Mapping) | where these env vars are set |
| [Lidar3D PerBeamTiming](Lidar3D-PerBeamTiming) | why per-beam timing matters for scan density |
