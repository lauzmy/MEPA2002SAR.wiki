# MEPA2002SAR Wiki

Welcome! **MEPA2002SAR** is a ROS 2 Jazzy / Gazebo Harmonic project for a
four-wheeled **mecanum-drive search-and-rescue robot** with a tilting 2D LiDAR,
thermal camera, and IMU.

The simulation provides:
- A 10 × 10 m enclosed Gazebo Harmonic arena with thermal target objects
- Mecanum-drive kinematics (omnidirectional movement)
- 2D SLAM via `slam_toolbox` and EKF-fused odometry via `robot_localization`
- 3D point-cloud assembly from a sinusoidally-tilting LiDAR
- Nav2 support for autonomous navigation

A physical robot launch (`gregor.launch.py`) is also included for deployment on
the real platform.

## Quick Start

```bash
# Clone and build
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/lauzmy/MEPA2002SAR.git
cd ~/ros2_ws && colcon build --symlink-install
source install/setup.bash

# Launch the simulation
ros2 launch ros_gz_bringup test_xacro.launch.py
```

See [Getting Started](Setup) for full prerequisites and step-by-step instructions.

## Wiki Pages

| Page | What it covers |
|------|----------------|
| [Getting Started](Setup) | Prerequisites, install, build, launch |
| [Architecture](Architecture) | System design, node graph, topic flow |
| [Workspace Layout](Workspace-Layout) | Package structure and file map |
| [Packages](Packages) | Detailed per-package reference |
| [Bringup & Launch](Bringup) | Launch files and their arguments |
| [Robot Model](Robot-Model) | URDF/xacro, sensors, Gazebo plugins |
| [Gazebo Simulation](Simulation-Assets) | World, spawning, plugins |
| [ROS Nodes & Topics](ROS-Nodes-and-Topics) | All running nodes, topics, TF tree |
| [Configuration Files](Configuration-Files) | YAML config reference |
| [Development Guide](Development-Guide) | How to extend the project |
