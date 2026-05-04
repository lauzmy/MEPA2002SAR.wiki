# Workspace Layout

Top-level structure:

```
.
├── compose.yml          container runtime definition
├── Dockerfile           ROS 2 image (desktop or headless)
├── Makefile             convenience targets: build, up, shell, x11 ...
├── entrypoint.sh        container entrypoint
├── src/
│   ├── ros_gz_application/     custom ROS 2 Python nodes
│   ├── ros_gz_bringup/         launch files + config YAML
│   ├── ros_gz_description/     URDF/xacro robot model + SDF models
│   ├── ros_gz_example_gazebo/  custom Gazebo plugins + SDF worlds
│   └── sensors/ldlidar/        physical LiDAR driver (placeholder)
├── build/               colcon build artefacts (generated)
├── install/             colcon install tree (generated)
└── log/                 colcon logs (generated)
```

## Package map

| Package | Dir | Purpose |
|---------|-----|---------|
| `ros_gz_application` | `src/ros_gz_application/` | `lidar_sweeper` + `laser_assembler` nodes |
| `ros_gz_bringup` | `src/ros_gz_bringup/` | All launch files and config YAMLs |
| `ros_gz_description` | `src/ros_gz_description/` | Robot URDF/xacro + SDF models |
| `ros_gz_gazebo` | `src/ros_gz_example_gazebo/` | Gazebo worlds + system plugins |
| `ldlidar` | `src/sensors/ldlidar/` | Physical LiDAR driver (LD06/LD19, full C++ implementation) |

## Key file paths

| File | Purpose |
|------|---------|
| `src/ros_gz_bringup/launch/test_xacro.launch.py` | Main simulation launch |
| `src/ros_gz_bringup/launch/gregor.launch.py` | Physical robot launch |
| `src/ros_gz_bringup/config/ros_gz_bridge.yaml` | Topic bridge definitions |
| `src/ros_gz_bringup/config/ekf.yaml` | EKF filter parameters |
| `src/ros_gz_bringup/config/mapper_params_online_async.yaml` | SLAM toolbox params |
| `src/ros_gz_bringup/config/nav2_params_protomota.yaml` | Nav2 parameters |
| `src/ros_gz_bringup/config/test_robot.rviz` | RViz2 layout |
| `src/ros_gz_description/models/xacro_test/test.urdf.xacro` | Robot model |
| `src/ros_gz_example_gazebo/worlds/test_xacro.sdf.xacro` | Simulation world |
| `src/ros_gz_application/nodes/lidar_sweeper.py` | LiDAR tilt node |
| `src/ros_gz_application/nodes/laser_assembler.py` | 3D cloud assembler node |
| `src/ros_gz_application/nodes/allocator.py` | Mecanum allocator + UART bridge (physical robot) |
| `src/ros_gz_application/nodes/IMU.py` | BNO085 IMU driver (physical robot) |
| `src/ros_gz_application/nodes/YOLO.py` | YOLO object detection node |
