# Lidar3D — CloudStamping

The cloud header stamp is set to `sweep_start_s` — the oldest beam in the current window. Individual `time` fields are non-negative offsets from that stamp.

Source: `src/gregor_application/nodes/lidar3d.py` line 555 comment: `# Stamp the cloud at the oldest beam (sweep start). See wiki: Lidar3D/CloudStamping.`

## Why sweep_start_s, not latest beam

MOLA-LO interprets the header stamp as the start of the observation window. It then uses per-point `time` fields to motion-compensate each beam within that window. If the header stamp were set to the latest beam (sweep end), all `time` offsets would be negative — violating MOLA-LO's contract that `time >= 0`.

Setting stamp = sweep start and `time = beam_capture - sweep_start_s` gives:
- Header stamp: `t_abs[0]` (first/oldest beam in assembled cloud)
- Per-point `time`: `beam_t - sweep_start_s`, which is `>= 0` by construction

Source: `lidar3d.py` lines 555-569.

## The stamp contract

```python
sweep_start_s = float(t_abs[0])

# strict-monotonic bump (see MonotonicStamps)
if sweep_start_s <= self._last_published_stamp:
    sweep_start_s = self._last_published_stamp + 1e-3
self._last_published_stamp = sweep_start_s

pts['time'] = np.clip((t_abs - sweep_start_s).astype(np.float32), 0.0, None)
```

Source: `lidar3d.py` lines 556-569.

The `np.clip(..., 0.0, None)` guards against the monotonic bump producing a negative offset for beams older than the bumped stamp. After bumping, some early beams have `t_abs - sweep_start_s < 0`; the clip converts them to 0.0. MOLA-LO treats `time=0` as "no within-sweep offset" rather than an error.

## MOLA-LO requirements

MOLA-LO `LidarOdometry` expects:
1. Header stamp = start of cloud (non-decreasing across clouds)
2. Per-point `time` = seconds since header stamp (non-negative)
3. Successive clouds: `cloud[n+1].stamp >= cloud[n].stamp`

Violations produce "timestamps went backwards" in the MOLA log. The [MonotonicStamps](Lidar3D-MonotonicStamps) page documents the bump guard that enforces requirement 3.

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D MonotonicStamps](Lidar3D-MonotonicStamps) | the bump guard on sweep_start_s |
| [Lidar3D PerBeamTiming](Lidar3D-PerBeamTiming) | how t_abs is computed per beam |
| [MolaLo StateEstimator Simple](MolaLo-StateEstimator-Simple) | the state estimator that processes these clouds |
