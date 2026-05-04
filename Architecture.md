# Architecture

MEPA2002SAR is a ROS 2 Jazzy workspace for a **mecanum-drive search-and-rescue
robot** simulated in Gazebo Harmonic. The same workspace also supports the
physical robot via `gregor.launch.py`.

## High-level flow

```mermaid
flowchart LR
  User -->|ros2 launch| Bringup["ros_gz_bringup\ntest_xacro.launch.py"]

  subgraph ROS2 ["ROS 2 Graph"]
    Bringup --> RSP["robot_state_publisher"]
    Bringup --> Bridge["ros_gz_bridge\nparameter_bridge"]
    Bringup --> Sweeper["lidar_sweeper"]
    Bringup --> Assembler["tilt_laser_assembler"]
    Bringup --> EKF["robot_localization\nekf_filter_node"]
    Bringup --> SLAM["slam_toolbox (async)"]
    Bringup --> RViz["rviz2"]
  end

  subgraph Gazebo ["Gazebo Harmonic"]
    World["test_xacro world"]
    Robot["test_robot\n(mecanum + sensors)"]
  end

  Bringup --> Gazebo
  Bridge <--> Gazebo
```

## Runtime topic flow

```mermaid
flowchart TD
  Teleop[Teleop / Nav2] -->|/test_robot/cmd_vel| Bridge
  Sweeper -->|/lidar_cmd_pos| Bridge
  Bridge -->|GZ cmd_vel + joint cmd| Gazebo

  Gazebo -->|scan, odometry, imu, joint_states, tf_static| Bridge
  Bridge -->|/test_robot/scan| SLAM
  Bridge -->|/test_robot/scan| Assembler
  Bridge -->|/test_robot/odometry| EKF
  Assembler -->|/assembled_cloud| RViz
  EKF -->|/odometry/filtered, odom->base_footprint TF| SLAM
  SLAM -->|/map, map->odom TF| RViz
```

## Key components

| Component | Package | Role |
|-----------|---------|------|
| `test_xacro.launch.py` | `ros_gz_bringup` | Orchestrates everything |
| `test.urdf.xacro` | `ros_gz_description` | Mecanum robot model + sensors |
| `test_xacro.sdf.xacro` | `ros_gz_example_gazebo` | Simulation world (arena) |
| `ros_gz_bridge.yaml` | `ros_gz_bringup` | ROS <-> Gazebo topic bridges |
| `ekf.yaml` | `ros_gz_bringup` | `robot_localization` EKF config |
| `lidar_sweeper.py` | `ros_gz_application` | Drives LiDAR tilt sinusoidally |
| `laser_assembler.py` | `ros_gz_application` | Assembles tilt sweeps into 3D cloud |
| `YOLO.py` | `ros_gz_application` | YOLO object detection on camera feed |
| `allocator.py` | `ros_gz_application` | Mecanum kinematics + UART to ESP32 (physical robot only) |
| `IMU.py` | `ros_gz_application` | BNO085 IMU driver (physical robot only) |
| `ekf_imu.yaml` | `ros_gz_bringup` | EKF config for physical robot (odometry + IMU) |

## Where to look

- Launch entry point: `src/ros_gz_bringup/launch/test_xacro.launch.py`
- Bridge config: `src/ros_gz_bringup/config/ros_gz_bridge.yaml`
- Robot model: `src/ros_gz_description/models/xacro_test/test.urdf.xacro`
- World: `src/ros_gz_example_gazebo/worlds/test_xacro.sdf.xacro`
