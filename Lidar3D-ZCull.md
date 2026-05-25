# Lidar3D — ZCull

Beams projected at the wrong tilt angle near sweep direction reversals produce points below the floor or above the ceiling. The `min_z_m` and `max_z_m` parameters cull these before the cloud is assembled.

Source: `src/gregor_application/nodes/lidar3d.py` lines 488-495. Comment at line 488: `# Z floor/ceiling cull — drops sub-floor artefacts from tilt latency. See wiki: Lidar3D/ZCull.`

## The problem

Tilt angle for each beam is obtained by interpolating the `AngleHistory` ring buffer at `beam_t`. Near a sweep direction reversal the servo briefly overshoots. The tilt angle read from the encoder lags the servo command by a few PWM cycles. Beams fired during that window are projected with a tilt angle that is stale by up to ~20 ms, which at 1.5 m range produces a Z error of:

```
ΔZ ≈ range × Δtilt ≈ 1.5 m × (6°/s × 0.02 s) × (π/180) ≈ ±3 mm
```

That is within noise. The more significant case is when the `AngleHistory` has very few samples (startup, UART hiccup) and the interpolation clips to the boundary value, projecting many beams at a single wrong tilt. Those clusters appear as vertical spikes or a false floor several centimetres below the actual floor.

## The fix

```python
z_mask = (z >= self._min_z) & (z <= self._max_z)
if not z_mask.all():
    x = x[z_mask]; y = y[z_mask]; z = z[z_mask]
    intensity = intensity[z_mask]; beam_t = beam_t[z_mask]
```

Source: `lidar3d.py` lines 489-495.

Default `min_z_m: -1000.0` and `max_z_m: 1000.0` effectively disable culling. Tune in `config/IRL/3d_mapping.yaml` once the floor's actual Z (in `base_link`) is measured. A typical indoor Gregor deployment uses `min_z_m: -0.05` to cut sub-floor noise while keeping the floor's own returns.

Source: `src/gregor_bringup/config/IRL/3d_mapping.yaml` — the `min_z_m` / `max_z_m` parameters under `lidar3d:`.

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D Projection](Lidar3D-Projection) | how tilt is applied in the projection math |
| [Lidar3D PerBeamTiming](Lidar3D-PerBeamTiming) | tilt interpolation timing |
| [Bringup Configuration Files](Bringup-Configuration-Files) | where min_z_m / max_z_m live in YAML |
