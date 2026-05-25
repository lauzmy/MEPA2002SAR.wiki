# Bringup — SimSpawn

Gregor spawns at Z=0.05 m in Gazebo simulation.

Source: `src/gregor_bringup/launch/3dMapping.launch.py` line 143. Comment: `# Z=0.05 keeps wheels just above ground so physics settles in <1 frame. See wiki: Bringup/SimSpawn.`

## Why Z=0.05

```python
spawn = Node(
    package='ros_gz_sim',
    executable='create',
    name='spawn_gregor',
    arguments=['-name', 'gregor', '-topic', 'robot_description',
               '-x', '2.0', '-y', '0.0', '-z', '0.05'],
    output='screen',
)
```

Source: `3dMapping.launch.py` lines 143-148.

If Gregor spawns at Z=0, the wheel collision spheres intersect the ground plane at the first physics step. The ODE contact solver applies a large corrective impulse that launches the robot upward (~0.2 m) before it settles. This produces two failure modes:

1. **Physics stutter** — the robot bounces for 2–5 seconds before the simulation stabilises. During this time the servo is active and the LD06 fires, so the first clouds contain corrupted geometry from the mid-bounce tilt position.

2. **First cloud captures mid-tilt** — if `sweep_period_s` is short (0.5 s) and the robot is still settling when the first flush fires, the first cloud's tilt angles are sampled mid-bounce. These are projected into `base_link` using a `base_link` frame that is still airborne, producing a cloud with walls at the wrong Z.

At Z=0.05, the wheels touch the ground at ~1 physics frame, the corrective impulse is small, and the robot settles in <0.1 s — before the first scan arrives.

## Failure mode if Z is changed

Spawning at Z=0.1 or higher introduces a small free-fall. The LD06 may fire during the fall. The first lidar3d cloud contains beams projected with the wrong chassis Z, which MOLA-LO ingests and bakes into the map origin. Subsequent clouds are correct but the map appears shifted vertically.

Spawning at Z=0.03 (wheel radius = 0.0375 m, so chassis is ~3 mm above ground) still causes a slight bounce. 0.05 m was chosen empirically as the minimum value that avoids the bounce on the reference Gazebo Harmonic + ODE version.

## Related pages

| Page | Relation |
|---|---|
| [Bringup Launch Files](Bringup-Launch-Files) | full sim branch description |
| [Lidar3D SimClock](Lidar3D-SimClock) | how bad first-cloud stamps are handled |
