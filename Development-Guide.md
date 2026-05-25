# Development Guide

## Coding standard

All source follows `docs/style-guide.md`. Key rules:

- **One-line comment limit.** If an explanation needs more than one line, it belongs in the wiki, not in source. The code keeps a one-liner pointer: `# See wiki: <Page>`. Source: `docs/style-guide.md` line 43.
- **Hardware identifiers and tunable values** use `declare_parameter()`. Physics constants and format identifiers are module-level `UPPER_SNAKE` constants. Source: `docs/style-guide.md` lines 11-24.
- **No restating the code.** Comments document why, not what. Restating comments are deleted. Source: `docs/style-guide.md` lines 53-55.
- **Descriptive names with units** in the identifier: `wheel_circumference_m`, `sweep_period_s`, `angle_offset_rad`. Source: `docs/style-guide.md` lines 30-31.

## Docker workflow

```bash
make build       # build the image
make up          # start the container
make shell       # exec in
colcon build --cmake-args -DBUILD_TESTING=ON
source install/setup.sh
```

Source: `Makefile` lines 9-27. Do not run `colcon` outside the container — the Pi's system Python and ROS install may differ from the image.

## Adding a Python node

1. Create `src/gregor_application/nodes/<name>.py` with a one-line module docstring.
2. Follow the file template in `docs/style-guide.md` lines 59-120. `__init__` order: parameters → publishers/subscribers → state → timers.
3. Register as a console script in `src/gregor_application/setup.py`.
4. Wire in the appropriate launch file under `src/gregor_bringup/launch/`.
5. Add all deployment-variable values as `declare_parameter()` calls with defaults in the appropriate YAML config.

## The `# See wiki:` breadcrumb convention

When a design decision needs more than one line, put the explanation in the wiki and leave a pointer:

```python
# Per-beam timing fallback when the LaserScan driver reports time_increment=0.
# See wiki: Lidar3D/PerBeamTiming. 0.0 disables the spread.
self.declare_parameter('assumed_scan_period_s', 0.1)
```

Source: `src/gregor_application/nodes/lidar3d.py` lines 288-290.

The breadcrumb format is `# See wiki: <SectionPrefix>/<PageSuffix>` where `SectionPrefix/PageSuffix` maps to the GitHub wiki page `SectionPrefix-PageSuffix`.

## Build and test

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
colcon test

# Quick syntax check before committing a Python node
python3 -m py_compile src/gregor_application/nodes/<node>.py
```

Source: `docs/restructure-spec.md` "Validation" section.

## Launch file conventions

From `docs/style-guide.md` lines 127-132:
- Same import grouping as Python nodes (stdlib → third-party → ROS).
- Top-level constants for paths, topic names, and default args.
- One `generate_launch_description()` with a clear return.
- Group nodes by subsystem with section comments when the file is long.

## Adding bridge topics (sim)

Edit `src/gregor_bringup/config/sim/3d_mapping_bridge.yaml` and restart the launch. Topic type strings must match the Gazebo message type on one side and the ROS message type on the other.

## Colcon workspace tips

- Workspace root inside the container: `/home/ubuntu/ros2_ws`.
- `source install/setup.sh` (not `setup.bash` — the image ships `sh` sourcing by default).
- After adding a new executable: `colcon build --packages-select gregor_application` for a fast rebuild.

## Dependencies

Declare all ROS deps in `package.xml`. Update the `Dockerfile` when new system dependencies are added. For Python packages not in apt, add them to the `pip install` layer in the Dockerfile rather than installing at runtime.

## Related pages

| Page | Relation |
|---|---|
| [Workspace Layout](Workspace-Layout) | where files live |
| [Packages](Packages) | package roles and node list |
| [Setup](Setup) | Docker container commands |
