# Bringup — MolaLo Frames

The `mola_lo.launch.py` frame parameters connect the MOLA-LO TF expectations to Gregor's URDF chain.

Source: `src/gregor_bringup/launch/3dMapping.launch.py` lines 273-278. Comment: `# base_link_frame=base_link relies on the EKF/RSP chain odom→base_footprint→base_link. # MOLA_TF_FOOTPRINT_LINK='' in mola_lo.launch.py disables MOLA's self-broadcast. # See wiki: Bringup/MolaLo-Frames.`

## `base_link_frame=base_link`

Passed from `3dMapping.launch.py` to `mola_lo.launch.py` as a launch argument:

```python
'base_link_frame': 'base_link',
```

Source: `3dMapping.launch.py` line 277. MOLA-LO uses this as the frame in which ICP alignment is performed and the localisation result is expressed. The point cloud from `lidar3d` is already in `base_link` (`output_frame: base_link`), so no additional TF lookup per cloud is needed.

## `MOLA_TF_FOOTPRINT_LINK=''`

Set in `mola_lo.launch.py` line 159. The upstream MOLA BridgeROS2 module, by default, broadcasts a `base_footprint → base_link` static TF at startup using its own internal `base_footprint_to_base_link_tf` parameter (identity). This conflicts with the same transform already published by `robot_state_publisher` from the URDF joint `base_footprint_to_base_link` (`xyz=(0,0,0.025)`, `rpy=(0,0,π/2)`).

Two publishers on the same parent→child TF gives `base_link` two parents, causing `tf2` to log "tree contains a loop" and report incorrect transforms.

Setting `MOLA_TF_FOOTPRINT_LINK=''` sets `base_footprint_frame: ''` in the generated MOLA system YAML, which BridgeROS2 treats as "don't broadcast this static TF". Source: `mola_lo.launch.py` lines 149-161 (long comment explaining the mechanism).

## Required TF chain

For MOLA to function correctly, the following chain must be live when MOLA starts (enforced by the 8-second startup delay — see [Bringup MolaLo Timing](Bringup-MolaLo-Timing)):

| Transform | Publisher | How |
|---|---|---|
| `odom → base_footprint` | `ekf_filter_node` | Dynamic, from wheel odom + IMU |
| `base_footprint → base_link` | `robot_state_publisher` | Static URDF joint |
| `base_link → upper_level_link` | `robot_state_publisher` | Static URDF joint |
| `upper_level_link → lidar_mount_link` | `robot_state_publisher` | Revolute (tilt angle from joint states) |
| `base_link → imu_link` (via upper_level_link) | `robot_state_publisher` | Static chain |

The `base_link → imu_link` path is required by `imu_gravity_correction` — MOLA looks up this TF to rotate the measured gravity vector into `base_link`. Without it, gravity is interpreted in `imu_link` axes (yawed −90° from `base_link`), causing the local map to tilt during turns. Source: `mola_lo.launch.py` lines 215-224 (long comment on `ignore_imu_pose_from_tf`).

## Related pages

| Page | Relation |
|---|---|
| [MolaLo Frames](MolaLo-Frames) | `base_footprint` vs `base_link` for offline |
| [Bringup MolaLo Timing](Bringup-MolaLo-Timing) | why TF chain must be ready first |
| [Hardware Robot Model](Hardware-Robot-Model) | URDF joint definitions |
