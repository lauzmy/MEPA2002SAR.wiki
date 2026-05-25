# LidarLeveler — PointCloud-Layout

The rotation is applied by reinterpreting the PointCloud2 wire bytes as a structured numpy array, mutating XYZ in-place, and rebuilding the message with the same layout. No point data is copied beyond what numpy's `matmul` requires.

Source: `src/gregor_application/nodes/lidar_leveler.py` lines 128-145. Comment at line 130: `# Reinterpret wire bytes as a structured array, rotate x/y/z on a writable copy, # rebuild the message with the same layout. See wiki: LidarLeveler/PointCloud-Layout.`

## The rotation

```python
def _rotate_cloud(self, msg: PointCloud2, R: np.ndarray) -> PointCloud2:
    n_pts = msg.width * msg.height
    raw = pc2.read_points(msg).copy()          # structured array: x,y,z,intensity,time,ring
    R32 = R.astype(np.float32, copy=False)
    xyz = np.empty((n_pts, 3), dtype=np.float32)
    xyz[:, 0] = raw['x']
    xyz[:, 1] = raw['y']
    xyz[:, 2] = raw['z']
    np.matmul(xyz, R32.T, out=xyz)             # in-place rotation; no extra allocation
    raw['x'] = xyz[:, 0]
    raw['y'] = xyz[:, 1]
    raw['z'] = xyz[:, 2]
    return self._clone_with_data(msg, raw.tobytes())
```

Source: `lidar_leveler.py` lines 128-145.

## Why `.copy()` on `read_points`

`sensor_msgs_py.read_points` returns a view into `msg.data`. A view into a ROS message buffer is read-only (the message is immutable once received). The `.copy()` call creates a writable structured array with the same field layout so the XYZ fields can be assigned back.

## Point layout compatibility

The input cloud from `lidar3d` has `point_step = 24` with fields `x, y, z, intensity, time, ring, _pad`. The `_rotate_cloud` method copies `intensity`, `time`, `ring`, and `_pad` unchanged — it only reassigns `x`, `y`, `z`. The output PointCloud2 is constructed via `_clone_with_data` which copies all metadata (fields, point_step, row_step, is_dense) from the input and only replaces the data buffer. Source: `lidar_leveler.py` lines 147-159.

## Zero-variant path

The zero-variant (identity rotation) is a direct publish of the unmodified `msg` without calling `_rotate_cloud`:

```python
if self._cloud_pub_zero is not None:
    self._cloud_pub_zero.publish(msg)
```

Source: `lidar_leveler.py` lines 105-107. No copy, no rotation, zero extra CPU cost.

## Related pages

| Page | Relation |
|---|---|
| [LidarLeveler Design](LidarLeveler-Design) | what leveling is for |
| [Lidar3D Overview](Lidar3D-Overview) | the cloud layout produced by lidar3d |
