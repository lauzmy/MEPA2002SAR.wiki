# Development Guide

## Add a new package
1. Create a new package in `src/` (example: `ros2 pkg create`).
2. Declare dependencies in `package.xml`.
3. Add build/install rules to `CMakeLists.txt`.
4. Build and source:
   ```bash
   colcon build
   source install/setup.bash
   ```

## Add a new ROS 2 node
1. Place the node in your package (Python or C++).
2. Install it in `CMakeLists.txt` (for Python scripts, use `install(PROGRAMS ...)`).
3. Reference it from a launch file in `ros_gz_bringup/launch/`.

## Add or update bridge topics
1. Edit `ros_gz_bringup/config/ros_gz_bridge.yaml`.
2. Restart the launch or re-run the launch file.

## Add a new Gazebo system plugin
1. Add a new `*.cc` file in `ros_gz_gazebo/src/`.
2. Add a library target in `ros_gz_gazebo/CMakeLists.txt`.
3. Reference the plugin in a world file under `ros_gz_gazebo/worlds/`.
4. Rebuild and source.

## Dependency hygiene
- Use `rosdep-install` so new dependencies are logged.
- Run `deps-status` to see if new apt/pip/rosdep packages were installed.
- Export changes with `deps-export-*` and update the Dockerfile when needed.

## Tips for keeping docs up to date
- Add a short section to this wiki when adding a new package or launch flow.
- Keep diagrams aligned with the latest topic and launch configuration.
