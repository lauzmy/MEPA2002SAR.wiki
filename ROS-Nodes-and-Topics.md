# ROS Nodes and Topics

This page lists all running nodes, the topics they use, and the expected TF frame tree when running the main simulation (`test_xacro.launch.py`).

---

## Running Nodes

### Simulation (`test_xacro.launch.py`)

| Node | Package | Description |
|------|---------|-------------|
| `gz_sim` (Gazebo) | `ros_gz_sim` | Runs the physics simulation |
| `robot_state_publisher` | `robot_state_publisher` | Reads URDF + `/joint_states` → publishes `/tf` |
| `parameter_bridge` | `ros_gz_bridge` | Bridges ROS ↔ Gazebo topics |
| `lidar_sweeper` | `ros_gz_application` | Publishes tilt commands to `/lidar_cmd_pos` |
| `tilt_laser_assembler` | `ros_gz_application` | Assembles tilt sweeps into a 3D point cloud |
| `yolo_coco_node` | `ros_gz_application` | Runs YOLO detection on `/camera/image_raw` |
| `ekf_filter_node` | `robot_localization` | Fuses odometry → `/odometry/filtered` + `odom→base_footprint` TF |
| `slam_toolbox` (async) | `slam_toolbox` | Builds a 2D occupancy map from `/test_robot/scan` |
| `rviz2` | `rviz2` | Visualization (optional, `rviz:=true` by default) |

### Physical robot (`gregor.launch.py`)

| Node | Package | Description |
|------|---------|-------------|
| `robot_state_publisher` | `robot_state_publisher` | Reads URDF → publishes `/tf` |
| `joint_state_publisher` | `joint_state_publisher` | Publishes static joint states |
| `allocator_node` | `ros_gz_application` | Mecanum kinematic allocator + UART bridge to ESP32; publishes `/gregor/odometry` |
| `imu_node` | `ros_gz_application` | BNO085 IMU driver; publishes `imu/data` |
| `ldlidar` | `ldlidar` | LD06 LiDAR driver; publishes `/test_robot/scan` |
| `lidar_sweeper` | `ros_gz_application` | Publishes tilt commands to `/lidar_cmd_pos` |
| `ekf_filter_node` | `robot_localization` | Fuses `/gregor/odometry` + `imu/data` → `odom→base_footprint` TF |
| `slam_toolbox` (async) | `slam_toolbox` | Builds a 2D occupancy map |

---

## Topics

### Topics received by the robot (ROS → Gazebo)

| Topic | Type | Published by | Consumed by |
|-------|------|-------------|------------|
| `/test_robot/cmd_vel` | `geometry_msgs/msg/Twist` | Teleop / Nav2 / user | `ros_gz_bridge` → Gazebo MecanumDrive |
| `/lidar_cmd_pos` | `std_msgs/msg/Float64` | `lidar_sweeper` | `ros_gz_bridge` → Gazebo JointPositionController |

### Topics published by the simulation (Gazebo → ROS)

| Topic | Type | Gazebo source | Consumed by |
|-------|------|--------------|------------|
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo clock | All nodes with `use_sim_time: true` |
| `/test_robot/odometry` | `nav_msgs/msg/Odometry` | MecanumDrive plugin | `ekf_filter_node` |
| `/test_robot/scan` | `sensor_msgs/msg/LaserScan` | gpu_lidar sensor | `tilt_laser_assembler`, `slam_toolbox`, Nav2 costmaps |
| `/test_robot/points` | `sensor_msgs/msg/PointCloud2` | gpu_lidar scan/points | User / RViz |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Thermal camera sensor | User / RViz |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Thermal camera sensor | User / RViz |
| `/imu` | `sensor_msgs/msg/Imu` | IMU sensor | (Currently not fused — see EKF config) |
| `/joint_states` | `sensor_msgs/msg/JointState` | JointStatePublisher plugin | `robot_state_publisher` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Gazebo pose_static | `/tf` tree |

### Topics published by application nodes

| Topic | Type | Published by | Consumed by |
|-------|------|-------------|------------|
| `/assembled_cloud` | `sensor_msgs/msg/PointCloud2` | `tilt_laser_assembler` | RViz / user |
| `/yolo_coco/image` | `sensor_msgs/msg/Image` | `yolo_coco_node` | RViz / user |
| `/gregor/odometry` | `nav_msgs/msg/Odometry` | `allocator_node` (physical robot) | `ekf_filter_node` |
| `imu/data` | `sensor_msgs/msg/Imu` | `imu_node` / BNO085 (physical robot) | `ekf_filter_node` |

### Topics published by SLAM and localization

| Topic | Type | Published by |
|-------|------|-------------|
| `/map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `robot_localization` EKF |

---

## TF Frame Tree

```
map
└── odom                        ← published by robot_localization EKF
    └── base_footprint          ← published by MecanumDrive plugin (via bridge) or EKF
        └── body_link           ← published by robot_state_publisher
            ├── front_left_wheel_link
            ├── front_right_wheel_link
            ├── rear_left_wheel_link
            ├── rear_right_wheel_link
            ├── lidar_hinge_link    ← tilt joint (driven by lidar_sweeper)
            │   └── lidar_link      ← LiDAR sensor origin
            ├── camera_link         ← thermal camera
            └── imu_link            ← IMU sensor
```

### Frame summary

| Frame | Source | Used by |
|-------|--------|---------|
| `map` | `slam_toolbox` | Nav2 global planner, RViz |
| `odom` | `robot_localization` EKF | All local navigation |
| `base_footprint` | MecanumDrive TF + EKF | Robot center at ground level |
| `body_link` | `robot_state_publisher` | Collision / visual root |
| `lidar_link` | `robot_state_publisher` | Scan frame_id for all laser scans |
| `camera_link` | `robot_state_publisher` | Camera frame_id |
| `imu_link` | `robot_state_publisher` | IMU frame_id |

---

## `lidar_sweeper` Node Details

**Script:** `src/ros_gz_application/nodes/lidar_sweeper.py`

Publishes a sinusoidal position command to the LiDAR tilt joint:

```
position = amplitude × sin(speed × t)
```

| Parameter | Default |
|-----------|-------|
| Amplitude | **0.0 rad** (tilt disabled by default — change `self.amplitude` to enable) |
| Speed | 2.0 rad/s |
| Publish rate | 20 Hz |
| Output topic | `/lidar_cmd_pos` (`std_msgs/Float64`) |

---

## `tilt_laser_assembler` (laser_assembler) Node Details

**Script:** `src/ros_gz_application/nodes/laser_assembler.py`

Remapped to subscribe to `/test_robot/scan` (via launch file remapping in `test_xacro.launch.py`).

| Parameter | Value |
|-----------|-------|
| Fixed frame | `odom` |
| Robot frame | `base_footprint` |
| Sweep duration | 2.0 s |
| Input topic | `/scan` (remapped to `/test_robot/scan`) |
| Output topic | `/assembled_cloud` (`sensor_msgs/PointCloud2`) |

**Processing pipeline:**

1. Receives `LaserScan` on `/test_robot/scan`
2. Projects each scan to `PointCloud2` in the laser frame using `laser_geometry`
3. Looks up the latest available TF from the laser frame to `odom` (uses `Time()` — latest transform, not scan timestamp)
4. Transforms the cloud into the `odom` fixed frame using `tf2_sensor_msgs`
5. Accumulates points for 2.0 s (one full LiDAR sweep)
6. Transforms the accumulated cloud back to `base_footprint`
7. Publishes as `/assembled_cloud`
