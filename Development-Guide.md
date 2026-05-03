# Development Guide

## Add a New Package

1. Create the package in `src/`:
   ```bash
   cd src/
   ros2 pkg create my_package --build-type ament_python
   ```
2. Declare dependencies in `package.xml`.
3. Add build/install rules to `CMakeLists.txt` or `setup.py`.
4. Build and source:
   ```bash
   colcon build --symlink-install && source install/setup.bash
   ```

## Add a New ROS 2 Node

1. Place the script in your package (e.g. `src/ros_gz_application/noder/`).
2. Install it in `CMakeLists.txt`:
   ```cmake
   install(PROGRAMS noder/my_node.py DESTINATION lib/${PROJECT_NAME})
   ```
3. Reference it from a launch file in `ros_gz_bringup/launch/`.

## Add or Update Bridge Topics

1. Edit `src/ros_gz_bringup/config/ros_gz_bridge.yaml`.
2. Restart the launch or re-run the launch file.

## Add a New Gazebo System Plugin

1. Add a new `.cc` file in `src/ros_gz_example_gazebo/src/`.
2. Add a library target in the package `CMakeLists.txt`.
3. Reference the plugin in a world file.
4. Rebuild and source.

## Add a New Gazebo World

1. Create `src/ros_gz_example_gazebo/worlds/my_world.sdf.xacro`.
2. Create a corresponding launch file in `ros_gz_bringup/launch/`.
3. Update `CMakeLists.txt` to install the new world file.
4. Rebuild and source.

## Docker Workflow

```bash
make build           # headless image
make build DESKTOP=1 # image with GUI (RViz/Gazebo)
make up              # start container
make shell           # open shell in container
make x11             # allow X11 from container (run on host first)
make recreate        # restart container
make logs            # follow container logs
make down            # stop containers
```

## Updating Nav2 Parameters

Edit `src/ros_gz_bringup/config/nav2_params_protomota.yaml` and relaunch. The
file is pre-tuned for mecanum (omnidirectional) movement with DWB controller.

## Dependency Hygiene

- Declare all ROS deps in `package.xml`.
- Run `rosdep install --from-paths src --ignore-src -r -y` to install missing deps.
- Update the `Dockerfile` when new system dependencies are added.
