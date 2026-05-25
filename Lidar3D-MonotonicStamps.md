# Lidar3D — MonotonicStamps

MOLA-LO requires that successive input cloud stamps are strictly increasing. If two clouds carry the same stamp (or a decreasing one), MOLA reports "timestamps went backwards" and either discards the cloud or corrupts the map.

Source: `src/gregor_application/nodes/lidar3d.py` lines 559-561.

## The problem

Clouds can share the same `sweep_start_s` in two cases:

1. **Sim clock at startup** — Gazebo's `/clock` starts at 0 and both the node clock and scan stamps begin at 0.0. Multiple flushes in the first second will compute `sweep_start_s = t_abs[0]` identically.
2. **After a SimClock backward-jump reset** — `_last_flush_t` is cleared and the first flush after recovery uses a timestamp near the post-jump origin.

## The fix

```python
if sweep_start_s <= self._last_published_stamp:
    sweep_start_s = self._last_published_stamp + 1e-3
self._last_published_stamp = sweep_start_s
```

Source: `lidar3d.py` lines 559-561.

Bump by exactly 1 ms rather than drop the cloud. Dropping would lose map data. The 1 ms gap is small enough that MOLA-LO's ICP registration sees it as a negligible time delta, but large enough that the strict `>` comparison MOLA uses internally passes.

The per-point `time` fields are clipped to `>=0.0` after the bump:

```python
pts['time'] = np.clip((t_abs - sweep_start_s).astype(np.float32), 0.0, None)
```

Source: `lidar3d.py` line 569. Without the clip, points captured before the bumped `sweep_start_s` would have negative `time` offsets, which violates MOLA-LO's timestamp contract (see [CloudStamping](Lidar3D-CloudStamping)).

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D SimClock](Lidar3D-SimClock) | the backward-jump events that trigger duplicate stamps |
| [Lidar3D CloudStamping](Lidar3D-CloudStamping) | the full stamp contract MOLA-LO expects |
