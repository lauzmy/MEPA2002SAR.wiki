# IMU — Gravity Correction

`IMU.py` publishes raw accelerometer output (with gravity included) in `linear_acceleration`. It does **not** subtract gravity before publishing.

Source: `src/gregor_application/nodes/IMU.py` line 126 comment: `# Raw accel (gravity included) — required by MOLA-LO. See wiki: IMU/Gravity-Correction.`

## Why raw acceleration

MOLA-LO's `imu_gravity_correction` feature expects raw accelerometer data that includes the gravity vector. It uses the measured gravity direction to constrain the ICP solver's roll/pitch estimate. If the node published linear acceleration (gravity removed), MOLA's gravity prior would receive a zero-mean signal and provide no constraint, causing the local map to tilt during turns.

The BNO085 exposes two relevant outputs:

| Feature | Attribute | Content |
|---|---|---|
| `BNO_REPORT_ACCELEROMETER` | `self._bno.acceleration` | Raw accel, gravity included |
| `BNO_REPORT_LINEAR_ACCELERATION` | `self._bno.linear_acceleration` | Gravity-removed (published diagnostics only, not in msg) |

Source: `IMU.py` lines 126-128:
```python
# Raw accel (gravity included) — required by MOLA-LO. See wiki: IMU/Gravity-Correction.
self._bno.enable_feature(BNO_REPORT_ACCELEROMETER, self._report_interval_us)
# LINEAR_ACCELERATION enabled for diagnostics only; not published.
self._bno.enable_feature(BNO_REPORT_LINEAR_ACCELERATION, self._report_interval_us)
```

The published message fills `msg.linear_acceleration` from `self._bno.acceleration` (raw), not from `self._bno.linear_acceleration`. Source: `IMU.py` lines 149, 167-168.

## Library version check

At startup the node verifies the library exposes `acceleration`:

```python
if not hasattr(self._bno, "acceleration"):
    raise RuntimeError(
        "BNO08x library does not expose 'acceleration' (raw accel "
        "with gravity). MOLA gravity correction will not work "
        "without it; upgrade adafruit-circuitpython-bno08x."
    )
```

Source: `IMU.py` lines 130-135. Older versions of `adafruit-circuitpython-bno08x` only exposed `linear_acceleration`.

## Downstream effect

`mola_lo.launch.py` enables `imu_gravity_correction: True` and sets `MOLA_IMU_GRAVITY_SIGMA_DEG=0.5`. This tight prior (0.5° vs upstream default 2.0°) works because the BNO085 reports gravity to <<1° on a static base. See [MolaLo Frames](MolaLo-Frames) and the comment in `mola_lo.launch.py` lines 113-128.

The offline `mola-map.sh` script sets `MOLA_IMU_GRAVITY_CORRECTION=false` because the pre-fused EKF odometry is used instead of raw IMU. See [MolaLo IMU Config](MolaLo-IMU-Config).

## Related pages

| Page | Relation |
|---|---|
| [MolaLo IMU Config](MolaLo-IMU-Config) | how MOLA consumes the IMU (offline vs live) |
| [LidarLeveler Design](LidarLeveler-Design) | uses IMU orientation (not raw accel) for cloud leveling |
