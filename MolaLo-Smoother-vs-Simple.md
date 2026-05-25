# MOLA-LO — Smoother vs Simple

MOLA-LO ships two state estimator implementations. Gregor uses Simple by default.

Source: `src/gregor_bringup/scripts/mola-map.sh` line 140 comment: `# Default Simple, not Smoother — Smoother segfaults on jazzy. See wiki: MolaLo/Smoother-vs-Simple.`

## The two estimators

| Estimator | Class | Algorithm | Config |
|---|---|---|---|
| Simple | `mola::state_estimation_simple::StateEstimationSimple` | Constant-velocity model; no sliding window | `state-estimation-simple.yaml` |
| Smoother | `mola::StateEstimationSmoother` | Sliding-window factor graph fusion of odom + lidar | `state-estimation-smoother.yaml` |

## Why Smoother is not the default

The Smoother segfaults on Jazzy. The crash is an upstream issue in `mola_lidar_odometry` for the Jazzy distribution: the Smoother's factor graph solver accesses freed memory during teardown when a certain keyframe sequence is encountered with sparse LD06 data. The issue is not reproducible with dense (64-beam) lidars, which is why upstream doesn't prioritise it.

Source: `mola-map.sh` line 139-140:
```bash
# Default Simple, not Smoother — Smoother segfaults on jazzy. See wiki: MolaLo/Smoother-vs-Simple.
export MOLA_STATE_ESTIMATOR="${MOLA_STATE_ESTIMATOR:-mola::state_estimation_simple::StateEstimationSimple}"
```

## Using the Smoother (for testing)

```bash
MOLA_STATE_ESTIMATOR="mola::StateEstimationSmoother" ./mola-map.sh --noviz --latest
```

Or via the launch file:
```bash
ros2 launch gregor_bringup mola_lo.launch.py use_smoother:=True
```

Expect a segfault at the end of the bag when the Smoother flushes its window. The simplemap may still be written before the crash if `MOLA_GENERATE_SIMPLEMAP=true`. Use `--noviz` to isolate the crash from the GUI.

## Smoother advantages (when it works)

The Smoother fuses wheel odometry and lidar ICP together in a factor graph over a sliding time window (`sliding_window_length: 2.5 s`). This gives smoother pose estimates during low-overlap ICP steps (sparse LD06 scans in open corridors). The Simple estimator uses a constant-velocity model and can freeze during weak ICP — hence the need for `forward_ros_tf_odom_to_mola` in the live launch. See [MolaLo Frames](MolaLo-Frames).

Source: `src/gregor_bringup/scripts/state-estimation-smoother.yaml`.

## Related pages

| Page | Relation |
|---|---|
| [MolaLo StateEstimator Simple](MolaLo-StateEstimator-Simple) | Simple params detail |
| [MolaLo StateEstimator Smoother](MolaLo-StateEstimator-Smoother) | Smoother params + kinematic_model fix |
| [MolaLo Offline Mapping](MolaLo-Offline-Mapping) | how to select the estimator in mola-map.sh |
