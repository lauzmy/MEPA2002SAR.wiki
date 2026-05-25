# Lidar3D — SweepWindow

The sweep eviction loop uses `<=` (not `<`) when comparing a revolution slice's latest beam timestamp against the cutoff.

Source: `src/gregor_application/nodes/lidar3d.py` line 529 comment: `# Cutoff is <=, not <. See wiki: Lidar3D/SweepWindow (handles equal-stamp Gazebo gpu_lidar revs).`

## The code

```python
cutoff = latest_t - self._sweep_period
while self._buf and float(self._buf[0].beam_t[-1]) <= cutoff:
    self._buf.popleft()
```

Source: `lidar3d.py` lines 531-532.

## Why `<=`

Gazebo's `gpu_lidar` sensor stamps every beam in a single scan identically — all 450 beams in a revolution share one timestamp. This means successive `RevolutionSlice` entries in `_buf` can have `beam_t[-1]` values that are equal when the sensor fires at the exact tick boundary.

With `<`: a slice at exactly `cutoff` would be retained. Suppose `sweep_period_s = 1.0` and the buffer has 10 slices all timestamped at `t=1.0`. `cutoff = 1.0 - 1.0 = 0.0`. Every slice with `beam_t[-1] < 0.0` would be evicted — none of them. The entire previous second's data stays in the buffer alongside the new data, doubling the cloud point count and including stale geometry.

With `<=`: slices at exactly `cutoff` are evicted. Ties are broken in favour of eviction, keeping only slices newer than the cutoff. On real hardware this edge case is rare (jitter means exact equality is unlikely), but in simulation it fires every frame.

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D Overview](Lidar3D-Overview) | sweep accumulator overview |
| [Lidar3D FlushTiming](Lidar3D-FlushTiming) | when flush is triggered |
| [Lidar3D SimClock](Lidar3D-SimClock) | other Gazebo clock edge cases |
