# Lidar3D — FlushTiming

The sweep flush is triggered from inside `_on_scan`, not from a separate `create_timer` callback.

Source: `src/gregor_application/nodes/lidar3d.py` line 236 comment: `# No separate flush timer; _flush_sweep is driven by _on_scan. See wiki: Lidar3D/FlushTiming.`

## Why no flush timer

A timer-driven flush would stamp the published cloud with the clock time at callback invocation, not the timestamp of the most recently accumulated beam. If a scan gap occurs (e.g. LD06 serial hiccup, sim pause), the timer fires and `latest_t` is the last beam from before the gap. The cloud would be stamped with a stale `sweep_start_s` relative to its actual content, causing MOLA-LO to either reject it (if older than its internal lookahead) or to accumulate a phantom pose jump when processing resumes.

By driving flush from `_on_scan`, the stamp is always derived from `t_abs[0]` — the oldest beam in the current window — which is guaranteed to be fresh relative to the scan just processed.

Source: `lidar3d.py` lines 503-506:

```python
latest_beam_t = float(beam_t[-1])
if self._last_flush_t == 0.0 or latest_beam_t - self._last_flush_t >= self._publish_period:
    self._last_flush_t = latest_beam_t
    self._flush_sweep()
```

## Rate control

`_last_flush_t` throttles calls to `_flush_sweep` to at most one per `publish_period_s` of beam time (not wall-clock time). When `publish_period_s == sweep_period_s` the result is disjoint clouds with no overlap. When `publish_period_s < sweep_period_s` consecutive clouds overlap (each contains the last `sweep_period_s` of data, published more frequently).

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D SimClock](Lidar3D-SimClock) | why _last_flush_t is cleared on backward jumps |
| [Lidar3D CloudStamping](Lidar3D-CloudStamping) | how sweep_start_s is set from the beam buffer |
