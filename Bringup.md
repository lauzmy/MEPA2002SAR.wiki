# Bringup & Launch

## Main Simulation: `test_xacro.launch.py`

**Package:** `ros_gz_bringup`

### What it does (in order)

1. Processes `test.urdf.xacro` -> `temp_robot.urdf` -> `model.sdf`
2. Processes `test_xacro.sdf.xacro` -> `temp_world.sdf`
3. Sets `GZ_SIM_RESOURCE_PATH` and starts Gazebo Harmonic with the arena
4. Starts `robot_state_publisher` with the generated URDF
5. Starts `ros_gz_bridge` (parameter_bridge) from `ros_gz_bridge.yaml`
6. Starts `lidar_sweeper` and `tilt_laser_assembler`
7. Starts `ekf_filter_node` (`robot_localization`)
8. Optionally starts `slam_toolbox` (online async)
9. Optionally starts `rviz2`

### Launch arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `rviz` | `true` | Open RViz2 |
| `slam` | `true` | Run slam_toolbox |
| `slam_params_file` | `mapper_params_online_async.yaml` | Path to SLAM config |

### Examples

```bash
# Default (RViz + SLAM enabled)
ros2 launch ros_gz_bringup test_xacro.launch.py

# Headless
ros2 launch ros_gz_bringup test_xacro.launch.py rviz:=false

# No SLAM
ros2 launch ros_gz_bringup test_xacro.launch.py slam:=false

# Custom SLAM params
ros2 launch ros_gz_bringup test_xacro.launch.py \
  slam_params_file:=/path/to/your/params.yaml
```

---

## Physical Robot: `gregor.launch.py`

Starts the full physical-robot stack: `robot_state_publisher`, `joint_state_publisher`, `allocator` (mecanum kinematics + UART to ESP32), `IMU` (BNO085 over I²C), `ldlidar` (LD06 sensor), `lidar_sweeper`, `slam_toolbox`, and `ekf_filter_node` (using `ekf_imu.yaml` which fuses odometry + IMU). Nav2 is configured but requires a separate launch.

> **Note:** RViz is defined in the launch file but is currently **not included** in the returned `LaunchDescription` — it must be started manually if needed.

```bash
ros2 launch ros_gz_bringup gregor.launch.py
```

---

## Bridge Configuration

Topic bridging is defined in `src/ros_gz_bringup/config/ros_gz_bridge.yaml`.

See [Configuration Files](Configuration-Files) for the full bridge table.

---

## Sending Commands

```bash
# Drive forward
ros2 topic pub /test_robot/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Strafe right (mecanum-specific)
ros2 topic pub /test_robot/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: -0.3, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

# Tilt LiDAR to ~30 deg
ros2 topic pub /lidar_cmd_pos std_msgs/msg/Float64 "{data: 0.5}"

# Keyboard teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args --remap cmd_vel:=/test_robot/cmd_vel
```
