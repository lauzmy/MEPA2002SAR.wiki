# Packages

## ros_gz_application
**Purpose:** application-specific ROS 2 nodes.

**Key files:**
- `launch/cmd_vel_publisher.py` – publishes `geometry_msgs/Twist` to `/diff_drive/cmd_vel`.

## ros_gz_bringup
**Purpose:** launch files and configuration to bring up simulations.

**Key files:**
- `launch/diff_drive.launch.py`
- `launch/rrbot_setup.launch.py`
- `config/ros_gz_bridge.yaml`

## ros_gz_description
**Purpose:** SDFormat robot models and environment hooks.

**Key files:**
- `models/diff_drive/model.sdf`
- `models/rrbot/model.sdf`
- `hooks/ros_gz_description.*.in`

## ros_gz_gazebo (package inside ros_gz_example_gazebo)
**Purpose:** Gazebo system plugins and world files.

**Key files:**
- `worlds/diff_drive.sdf`
- `src/BasicSystem.cc`, `src/FullSystem.cc`
- `hooks/ros_gz_gazebo.*.in`

## Dependency notes
Package dependencies are declared in each package’s `package.xml`. Build rules and installs are in the package `CMakeLists.txt`.
