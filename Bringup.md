# Bringup & Launch

This workspace provides two main launch files in `ros_gz_bringup`.

## Diff-drive simulation
Launch file: `diff_drive.launch.py`

What it does:
- launches Gazebo Sim with the diff-drive world
- loads robot description from SDFormat
- runs the ROS↔Gazebo bridge
- runs the `cmd_vel_publisher` node
- optionally opens RViz

Key parameters:
- `rviz` (default: `true`)
- `linear_x` (default: `0.5`)
- `angular_z` (default: `0.0`)
- `publish_hz` (default: `10.0`)

Example:
```bash
ros2 launch ros_gz_bringup diff_drive.launch.py rviz:=true linear_x:=0.3 angular_z:=0.2 publish_hz:=15.0
```

## RRBot visualization
Launch file: `rrbot_setup.launch.py`

What it does:
- starts `joint_state_publisher_gui`
- starts `robot_state_publisher`
- optionally opens RViz

Example:
```bash
ros2 launch ros_gz_bringup rrbot_setup.launch.py rviz:=true
```

## Bridge configuration
Topic bridging for the diff-drive model is defined in:
- `ros_gz_bringup/config/ros_gz_bridge.yaml`

This maps ROS 2 topics like `/diff_drive/cmd_vel` and `/diff_drive/odometry` to their Gazebo equivalents.
