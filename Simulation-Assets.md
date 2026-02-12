# Simulation Assets

## Worlds
- `ros_gz_gazebo/worlds/diff_drive.sdf` defines the demo world and includes the diff-drive model.

The world loads Gazebo system plugins such as:
- `gz::sim::systems::Physics`
- `gz::sim::systems::Sensors`
- `gz::sim::systems::SceneBroadcaster`
- `gz::sim::systems::UserCommands`

It also loads example system plugins:
- `ros_gz_gazebo::BasicSystem`
- `ros_gz_gazebo::FullSystem`

## Models
- `ros_gz_description/models/diff_drive/model.sdf`
- `ros_gz_description/models/rrbot/model.sdf`

The diff-drive model includes a `gpu_lidar` sensor and a diff-drive system plugin.

## Environment hooks
Packages `ros_gz_description` and `ros_gz_gazebo` install `ament_environment_hooks` that set:
- `GZ_SIM_RESOURCE_PATH` (find models and worlds)
- `GZ_SIM_SYSTEM_PLUGIN_PATH` (find system plugins)

These variables are applied when you source `install/setup.bash`.

## Adding a new model or world
1. Add model files under `ros_gz_description/models/<your_model>`.
2. Add world files under `ros_gz_gazebo/worlds/`.
3. Rebuild and re-source the workspace:
   - `colcon build`
   - `source install/setup.bash`
