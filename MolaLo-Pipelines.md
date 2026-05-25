# MOLA-LO — Pipelines

Two LiDAR odometry pipeline YAMLs are available from `mola_lidar_odometry`. Gregor uses `lidar3d-default.yaml`.

Source: `src/gregor_bringup/scripts/mola-map.sh` lines 89-93. Comment: `# LO pipeline. See wiki: MolaLo/Pipelines for why lidar3d-default beats lidar3d-gicp-optimize-twist on our slow indoor + sparse LD06 cloud.`

## The two pipelines

| Pipeline YAML | ICP variant | Optimise twist | Use case |
|---|---|---|---|
| `lidar3d-default.yaml` | Point-to-plane ICP | No | Sparse slow indoor, default |
| `lidar3d-gicp-optimize-twist.yaml` | GICP (point-to-point) | Yes | Dense fast outdoor |

Both live in the `mola_lidar_odometry` install tree at `pipelines/`.

## Why `lidar3d-default` for Gregor

**GICP + optimize-twist trades more computation for better accuracy on dense, fast clouds.** On the LD06's sparse single-ring tilt sweep:

1. **GICP normal estimation is unreliable** — normals are computed per-voxel in the local map. With ~2000 points per cloud spread over a 40° tilt arc, the voxel population per surface is too thin for stable normal estimation. Point-to-plane ICP with map-level normals (which accumulates over many sweeps) is more robust.

2. **Optimize-twist adds a second optimisation pass** that refines the twist (velocity) jointly with the pose. For a robot moving at <0.5 m/s indoors and producing a cloud every 0.5 s, the per-sweep twist is small and the refinement oscillates rather than converges on sparse data.

3. **CPU budget** — the Raspberry Pi 4 runs the full stack (lidar3d + EKF + MOLA-LO + RViz). The GICP-twist variant uses approximately 40% more CPU per ICP step. At 2 Hz cloud rate, that pushes the CPU above the latency budget.

Source: `mola-map.sh` lines 91-93.

## `filter-pipeline.yaml`

`src/gregor_bringup/scripts/filter-pipeline.yaml` defines a point-cloud pre-filter (bounding box + Statistical Outlier Removal) applied before ICP. It is referenced from the MOLA system YAML but is currently unused in the default pipeline (the system YAML points to the upstream `lidar3d-default.yaml` which has its own filter chain). Source: `filter-pipeline.yaml`.

## Overriding the pipeline

```bash
MOLA_ODOMETRY_PIPELINE_YAML=/path/to/lidar3d-gicp-optimize-twist.yaml ./mola-map.sh --noviz --latest
```

Or in the live launch:
```python
SetEnvironmentVariable('MOLA_ODOMETRY_PIPELINE_YAML', pipeline_yaml),
```

Source: `mola_lo.launch.py` line 101.

## Related pages

| Page | Relation |
|---|---|
| [MolaLo Offline Mapping](MolaLo-Offline-Mapping) | how the pipeline is selected in mola-map.sh |
| [MolaLo SparseLD06 Tuning](MolaLo-SparseLD06-Tuning) | other tuning parameters |
