# Hardware — Simulation Assets

`gregor_sim_description` holds Gazebo world files and simulation model assets. It was merged from two former packages (`ros_gz_description` + `ros_gz_example_gazebo`) during the 2026-05 restructure. Source: `docs/restructure-spec.md` "Merges" section.

## Package layout

```
src/gregor_sim_description/
├── worlds/
│   └── test_xacro.sdf.xacro    # Gazebo arena
├── models/
│   └── ...                      # additional model assets
├── hooks/
│   └── gregor_sim_description.{sh,dsv}.in   # GZ_SIM_RESOURCE_PATH export
└── CMakeLists.txt
```

## World file

`worlds/test_xacro.sdf.xacro` — a walled indoor arena with thermal target objects. The robot is **not** embedded in the world SDF; it is spawned separately by `ros_gz_sim create` in `3dMapping.launch.py`.

The world is processed by `xacro` at launch time and written to a temp file:

```python
world_sdf = subprocess.check_output(['xacro', world_xacro]).decode('utf-8')
with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as wf:
    wf.write(world_sdf)
    world_file_path = wf.name
```

Source: `src/gregor_bringup/launch/3dMapping.launch.py` lines 108-112.

## Environment hook

`gregor_sim_description.sh.in` sets `GZ_SIM_RESOURCE_PATH` to include both `models/` and `worlds/`. This is used by Gazebo to find model meshes and world files after `colcon build`. Source: `docs/restructure-spec.md` "Merges" section.

The launch file also sets `GZ_SIM_RESOURCE_PATH` directly in `os.environ` and via `SetEnvironmentVariable` to ensure it propagates to `IncludeLaunchDescription` subprocesses. Source: `3dMapping.launch.py` lines 116-123. The comment explains why both are needed:

> `SetEnvironmentVariable` alone doesn't reliably propagate to `IncludeLaunchDescription` subprocesses.

## Spawn Z=0.05 constraint

Gregor spawns at `z=0.05` to avoid a physics bounce from wheel-ground intersection. Changing this value affects the first lidar clouds. See [Bringup SimSpawn](Bringup-SimSpawn) for the full explanation.

## Dropped C++ plugin scaffolding

`BasicSystem.cc` and `FullSystem.cc` from the former `ros_gz_example_gazebo` were dropped. They were unmodified Open Robotics template code that the test world does not load. Source: `docs/restructure-spec.md`.

## Related pages

| Page | Relation |
|---|---|
| [Bringup SimSpawn](Bringup-SimSpawn) | Z=0.05 spawn rationale |
| [Bringup Launch Files](Bringup-Launch-Files) | how the world is loaded |
| [Hardware Robot Model](Hardware-Robot-Model) | the URDF the sim uses |
