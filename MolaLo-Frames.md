# MOLA-LO — Frames

Two frame choices require explanation: why `base_footprint` is used as `MOLA_TF_BASE_LINK` in the offline script, and why `MOLA_TF_FOOTPRINT_LINK` is set to empty in the live launch.

## `MOLA_TF_BASE_LINK=base_footprint` (offline)

Source: `src/gregor_bringup/scripts/mola-map.sh` line 138 comment: `# Anchor on base_footprint to avoid the ~25 mm Z bias from going via base_link. See wiki: MolaLo/Frames.`

```bash
export MOLA_TF_BASE_LINK="${MOLA_TF_BASE_LINK:-base_footprint}"
```

The `base_footprint → base_link` URDF joint has `xyz=(0, 0, 0.025)` — a 25 mm Z offset (the chassis floor height). If MOLA anchors on `base_link`, the map origin is 25 mm off the ground. For indoor flat-floor mapping this causes the floor returns to appear at Z = −0.025 m rather than 0, which creates a minor but persistent noise floor in the simplemap.

Using `base_footprint` (ground plane) as the anchor keeps the map Z = 0 on the floor.

## `mola_tf_base_link=base_link` (live launch)

Source: `src/gregor_bringup/launch/3dMapping.launch.py` lines 273-278.

In the live launch `3dMapping.launch.py` passes `base_link_frame=base_link` to `mola_lo.launch.py`. The difference from offline is intentional: the live launch uses `forward_ros_tf_odom_to_mola=True`, which feeds the EKF's `odom→base_footprint` TF as a motion prior. MOLA resolves `odom→base_link` through the chain `odom→base_footprint→base_link` (RSP static). The extra 25 mm Z is acceptable in live mode because the map is not being saved to disk and the robot's Nav2 costmap works in the `odom` frame.

## `MOLA_TF_FOOTPRINT_LINK=''` (live launch)

Source: `src/gregor_bringup/launch/mola_lo.launch.py` lines 149-161. Comment:

> Setting MOLA_TF_FOOTPRINT_LINK to an empty string makes the YAML's `base_footprint_frame` empty, which the BridgeROS2 source treats as "don't broadcast". Without this, BridgeROS2 publishes a static `base_footprint → base_link` TF at startup using an identity transform, conflicting with the URDF static joint already broadcast by robot_state_publisher (xyz=(0,0,0.025), yaw=90°), giving base_link two parents and tf2 reports a "tree contains a loop".

```python
SetEnvironmentVariable('MOLA_TF_FOOTPRINT_LINK', ''),
```

Source: `mola_lo.launch.py` line 159.

## TF resolution path

```mermaid
graph LR
    MAP["map"]
    ODOM["odom"]
    BF["base_footprint"]
    BL["base_link"]

    MAP -->|"MOLA BridgeROS2<br>(map→odom)"| ODOM
    ODOM -->|"EKF<br>(odom→base_footprint)"| BF
    BF -->|"RSP static URDF joint<br>xyz=(0,0,0.025) rpy=(0,0,π/2)"| BL

    style MAP fill:#1e3a5f,stroke:#4a9eed,color:#e0e0e0
    style ODOM fill:#2d4a3e,stroke:#4aba8a,color:#e0e0e0
    style BF fill:#5a4a2e,stroke:#d4a84b,color:#e0e0e0
    style BL fill:#2d2d3d,stroke:#7a7a8a,color:#e0e0e0
```

<!-- Sources: src/gregor_bringup/launch/mola_lo.launch.py lines 149-161, src/gregor_description/urdf/gregor.urdf lines 4-19 -->

MOLA publishes only `map→odom`. The EKF owns `odom→base_footprint`. RSP owns `base_footprint→base_link` (static). No conflicts, no loop.

## Related pages

| Page | Relation |
|---|---|
| [Bringup MolaLo Frames](Bringup-MolaLo-Frames) | live launch frame parameters |
| [Hardware Robot Model](Hardware-Robot-Model) | URDF base_footprint→base_link joint |
| [MolaLo Offline Mapping](MolaLo-Offline-Mapping) | offline script frame context |
