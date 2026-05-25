# Lidar3D — SimClock

Gazebo's `/clock` can jump backwards when the simulation is paused, reset, or scrubbed. Two separate guards in `_on_scan` protect the sweep accumulator against those events.

Source: `src/gregor_application/nodes/lidar3d.py` lines 415-435.

## Guard 1 — large clock skew (>5 s from node clock)

```python
if node_t > 0.0 and abs(scan_t - node_t) > 5.0:
    with self._buf_lock:
        self._buf.clear()
    return
```

Source: `lidar3d.py` lines 419-422.

If a scan's stamp differs from wall-clock by more than 5 seconds the accumulator is cleared and the scan dropped. This fires at Gazebo startup (before `/clock` and the node clock have synchronised) and on large scrubs.

## Guard 2 — backward jump (>1 s regression)

```python
if self._last_scan_t > 0.0 and scan_t < self._last_scan_t - 1.0:
    self.get_logger().warning(...)
    with self._buf_lock:
        self._buf.clear()
    self._last_flush_t = 0.0
    self._last_scan_t = scan_t
    return
```

Source: `lidar3d.py` lines 427-435.

A 1-second tolerance avoids false trips on normal jitter. On a confirmed backward jump: the accumulator is cleared and `_last_flush_t` is reset to 0 so the next flush is not gated by a stale `publish_period_s` window.

## What is NOT reset

`_last_published_stamp` is intentionally not reset. That guard lives in `_flush_sweep` and enforces strict-monotonic cloud stamps for MOLA-LO (see [MonotonicStamps](Lidar3D-MonotonicStamps)). Resetting it here would allow a post-backward-jump cloud to carry a stamp older than a previously published one, which MOLA-LO would reject with a "timestamps went backwards" error. The bump logic in `_flush_sweep` handles this correctly without requiring a reset.

Source: `lidar3d.py` line 201 (`_last_published_stamp`), comment at line 426.

## State machine

```mermaid
stateDiagram-v2
    [*] --> Running
    Running --> Cleared: scan_t > node_t + 5s OR<br>node_t > scan_t + 5s
    Running --> Cleared: scan_t < last_scan_t - 1.0s
    Cleared --> Running: next valid scan arrives
    Running --> Running: valid scan processed

    note right of Cleared
      _buf cleared
      _last_flush_t = 0
      _last_published_stamp NOT reset
    end note
```

<!-- Sources: src/gregor_application/nodes/lidar3d.py lines 415-435 -->

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D Overview](Lidar3D-Overview) | node overview |
| [Lidar3D MonotonicStamps](Lidar3D-MonotonicStamps) | why _last_published_stamp is not reset |
| [Lidar3D FlushTiming](Lidar3D-FlushTiming) | why _last_flush_t reset matters |
