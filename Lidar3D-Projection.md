# Lidar3D — Projection

The 3D projection from laser frame to `base_link` is baked into each beam at scan time rather than looked up from `/tf` on every beam.

Source: `src/gregor_application/nodes/lidar3d.py` lines 478-486. Parameter comment at line 281: `# Geometry — base_link → tilt-axis hinge point, in metres. See wiki: Lidar3D/Projection.`

## Kinematic chain

The physical chain from URDF is:

```
laser → [LiDAR-Mount_Rigid-4, fixed, xyz=(0,0,0.00615)]
      → lidar_mount_link
      → [Upper-Level_Revolute-3, revolute, axis=(1,0,0), tilt angle θ]
      → upper_level_link
      → [Chassie_Rigid-2, fixed, xyz=(0.000154,-0.007561,0.008)]
      → base_link
```

Source: `src/gregor_description/urdf/gregor.urdf` joints `LiDAR-Mount_Rigid-4`, `Upper-Level_Revolute-3`, `Chassie_Rigid-2`.

## Why it is baked

A live `tf2.do_transform_cloud()` per scan would require at least two TF lookups per beam at the beam's timestamp. TF buffering latency on a Raspberry Pi under load is 1–5 ms, and the encoder samples arrive at 200 Hz (5 ms). Interpolating TF for 450 beams × 10 scans/s = 4500 lookups/s is CPU-wasteful and risks TF buffer overruns. Instead, the projection is computed analytically from the tilt angle interpolated from `AngleHistory`.

## The math

```python
# Standard 2-D projection in the laser frame.
x_l = ranges * np.cos(theta)
y_l = ranges * np.sin(theta)

# laser → lidar_mount_link (Rz(π) + (0,0,sensor_z_offset)), then tilt about base_link X
# and translate by hinge offset. See wiki: Lidar3D/Projection.
qx = -x_l       # Rz(π): x → -x
qy = -y_l       # Rz(π): y → -y
qz = self._z_off  # 0.00615 m Z offset (laser sits above mount hinge)
cos_t = np.cos(tilt)
sin_t = np.sin(tilt)
x = (qx + self._hinge[0]).astype(np.float32)
y = (qy * cos_t - qz * sin_t + self._hinge[1]).astype(np.float32)
z = (qy * sin_t + qz * cos_t + self._hinge[2]).astype(np.float32)
```

Source: `lidar3d.py` lines 474-486.

Steps:
1. `Rz(π)` — the `LiDAR-Mount_Rigid-4` joint has `rpy=(0,0,π)`, rotating `(x_l, y_l)` to `(-x_l, -y_l)`.
2. Z offset — the laser link sits `sensor_z_offset_m = 0.00615 m` above the hinge axis (the `LiDAR-Mount_Rigid-4` joint's `xyz=(0,0,0.00615)`).
3. Tilt rotation about the hinge's X axis by angle `θ`.
4. Translate by `hinge_xyz_m = [0.00015423, -0.007561, 0.09175145]` — the `Chassie_Rigid-2` joint's `xyz` plus the `upper_level_link` Z height, pre-computed to the hinge point in `base_link`. Source: `lidar3d.py` line 282.

## Parameters

| Parameter | Default | Source in URDF |
|---|---|---|
| `hinge_xyz_m` | `[0.00015423, -0.007561, 0.09175145]` | Derived from `Chassie_Rigid-2` + `Upper-Level_Revolute-3` origins |
| `sensor_z_offset_m` | `0.00615` | `LiDAR-Mount_Rigid-4` joint `xyz=(0,0,0.00615)` |

## Related pages

| Page | Relation |
|---|---|
| [Hardware Robot Model](Hardware-Robot-Model) | full URDF link/joint table |
| [Lidar3D PerBeamTiming](Lidar3D-PerBeamTiming) | how per-beam tilt is interpolated |
| [Lidar3D ZCull](Lidar3D-ZCull) | culling artefacts from stale tilt angles |
