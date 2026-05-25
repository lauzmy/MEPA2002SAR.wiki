# Bringup — MolaLo Timing

MOLA-LO is delayed 8 seconds after the rest of the stack.

Source: `src/gregor_bringup/launch/3dMapping.launch.py` line 40: `MOLA_LO_STARTUP_DELAY_S = 8.0` and comment: `# Delay MOLA-LO startup so RSP/EKF/Gazebo populate /tf before MOLA's first REP-105 lookup. See wiki: Bringup/MolaLo-Timing.`

## Why 8 seconds

MOLA-LO's `BridgeROS2` module performs a TF lookup from `base_link` (or `base_footprint`) to `map` on its first cloud. This requires the full chain:

```
map → odom (MOLA itself will eventually publish this, but starts from identity)
odom → base_footprint (EKF)
base_footprint → base_link (RSP, from URDF)
```

On startup:
- `robot_state_publisher` takes ~1 s to parse the URDF and start publishing `/tf_static` for all fixed joints.
- The EKF takes ~2–3 s to receive its first `/wheel/odometry` and `/imu/data` messages and start publishing `odom→base_footprint`.
- In sim mode, Gazebo takes 3–5 s to load the world, spawn the robot, and start publishing sensor data.

If MOLA starts before the TF chain is populated, its first REP-105 lookup fails. MOLA logs a warning and proceeds without the odom prior for that step. However, with `forward_ros_tf_odom_to_mola=True`, MOLA also tries to read the `odom→base_footprint` TF from the bag or live `/tf`. A missing early TF causes the first ICP steps to use an identity prior, which is fine for small initial motion but can cause a jump in the map when the TF chain arrives mid-session.

The 8-second delay is conservative: it covers the worst case (Gazebo slow to load, EKF slow to receive first sensor data) with margin. Reducing it below 5 s risks the jump on slow hardware.

Source: `3dMapping.launch.py` lines 39-40 and usage at lines 194-195 (sim) and 267-268 (real).

## Implementation

```python
TimerAction(period=MOLA_LO_STARTUP_DELAY_S, actions=[mola_lo])
```

Source: `3dMapping.launch.py` line 194. `MOLA_LO_STARTUP_DELAY_S = 8.0` is a module-level constant — changing it requires re-running the launch, not a ROS parameter set.

## Related pages

| Page | Relation |
|---|---|
| [Bringup Launch Files](Bringup-Launch-Files) | launch sequence overview |
| [Bringup MolaLo Frames](Bringup-MolaLo-Frames) | TF chain MOLA depends on |
