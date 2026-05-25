# Lidar3D — PerBeamTiming

Each beam in a `LaserScan` must carry an absolute timestamp so that per-beam tilt interpolation is accurate. The LD06 driver has three quality tiers depending on firmware version and the `ldlidar` driver build used.

Source: `src/gregor_application/nodes/lidar3d.py` lines 445-457. Comment at line 444: `# Per-beam timestamps — see wiki: Lidar3D/PerBeamTiming for the three driver cases.`

## The three tiers

```mermaid
flowchart TD
    A{"time_increment > 0<br>AND scan_time > 0?"}
    B["Tier 1: stamp = scan-start<br>beam_t = stamp + i * dt"]
    C{"time_increment > 0<br>scan_time == 0?"}
    D["Tier 2: stamp = scan-end (legacy)<br>beam_t = stamp - (n-1-i) * dt"]
    E{"assumed_scan_period_s > 0?"}
    F["Tier 3: fallback<br>dt_assumed = period / (n-1)<br>beam_t = stamp - (n-1-i) * dt_assumed"]
    G["Tier 4: all beams at scan stamp<br>(no spread)"]

    A -->|Yes| B
    A -->|No| C
    C -->|Yes| D
    C -->|No| E
    E -->|Yes| F
    E -->|No| G

    style B fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style D fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style F fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style G fill:#4a2e2e,stroke:#d45b5b,color:#e0e0e0
```

<!-- Sources: src/gregor_application/nodes/lidar3d.py lines 445-457 -->

| Tier | `time_increment` | `scan_time` | Stamp meaning | Per-beam formula |
|---|---|---|---|---|
| 1 (correct) | `> 0` | `> 0` | scan start | `stamp + i * dt` |
| 2 (legacy LD06) | `> 0` | `0` | scan end | `stamp - (n-1-i) * dt` |
| 3 (fallback) | `0` | any | scan end (assumed) | `stamp - (n-1-i) * (period/n)` |
| 4 (no spread) | `0` | any | scan stamp | all beams at same time |

Source: `lidar3d.py` lines 449-457.

## Why it matters

Per-beam tilt interpolation uses `np.interp(beam_t, t_hist, ang_hist)`. If all beams carry the same timestamp, they all get the same tilt angle — producing a flat 2D ring instead of a tilted arc. With a 4-second sweep period and ~100 ms per revolution, a single revolution spans ~4° of tilt. Assigning all beams the same tilt collapses that to zero and generates visible "ladder" streaks between walls in the 3D map. Source: `src/gregor_bringup/config/IRL/3d_mapping.yaml` lines 26-44 (why-comment on the sweep period choice).

## Driver quality

The fixed LD06 driver (`sensors/ldlidar`) correctly sets both `time_increment` and `scan_time`, landing in Tier 1. If you swap to an unpatched upstream driver, the node falls through to Tier 3 using `assumed_scan_period_s: 0.1` from `3d_mapping.yaml`.

## Related pages

| Page | Relation |
|---|---|
| [Lidar3D Overview](Lidar3D-Overview) | node overview |
| [Lidar3D Projection](Lidar3D-Projection) | how per-beam tilt is used in 3D projection |
| [Bringup Configuration Files](Bringup-Configuration-Files) | `assumed_scan_period_s` in YAML |
