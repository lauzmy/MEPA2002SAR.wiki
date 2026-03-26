# Architecture

This project is a ROS 2 workspace that launches Gazebo Sim, loads SDFormat models, bridges topics between ROS 2 and Gazebo, and runs a small application node to publish `cmd_vel`.

## High-level flow
```mermaid
flowchart LR
  Host[Host OS] -->|docker compose| Container[ROS 2 Container]
  Container --> WS[Workspace: /home/ros/ros2_ws]

  subgraph WS [ROS 2 Workspace]
    Bringup["ros_gz_bringup<br>launch files"]
    Description["ros_gz_description<br>models"]
    GazeboPkg["ros_gz_gazebo<br>worlds + system plugins"]
    App["ros_gz_application<br>cmd_vel publisher"]
    Bridge["ros_gz_bridge<br>parameter_bridge"]
    Sim["Gazebo Sim<br>gz_sim.launch.py"]
  end

  Bringup --> Sim
  Bringup --> Bridge
  Bringup --> App
  Bringup --> Description
  Bringup --> GazeboPkg
  Description --> Sim
  GazeboPkg --> Sim
  Bridge <--> Sim
  App --> Bridge
```

## Runtime topic flow (diff_drive)
```mermaid
flowchart TD
  AppNode[cmd_vel_publisher.py] -->|/diff_drive/cmd_vel ROS| Bridge
  Bridge -->|/model/diff_drive/cmd_vel GZ| Gazebo
  Gazebo -->|/clock, /odometry, /scan, /tf GZ| Bridge
  Bridge -->|ROS topics| ROS2[ROS 2 graph]
```

## Key components
- `ros_gz_bringup` ties everything together via launch files and configuration.
- `ros_gz_description` provides SDFormat robot models.
- `ros_gz_gazebo` provides Gazebo worlds and system plugins.
- `ros_gz_application` contains application-level nodes (example: velocity command publisher).
- `ros_gz_bridge` is configured with YAML to bridge ROS and Gazebo topics.

## Where to look
- Launch entrypoints: [src/ros_gz_bringup/launch](../tree/main/src/ros_gz_bringup/launch)
- Bridge config: [src/ros_gz_bringup/config/ros_gz_bridge.yaml](../tree/main/src/ros_gz_bringup/config/ros_gz_bridge.yaml)
- Gazebo world: [src/ros_gz_example_gazebo/worlds/diff_drive.sdf](../tree/main/src/ros_gz_example_gazebo/worlds/diff_drive.sdf)
- Models: [src/ros_gz_description/models](../tree/main/src/ros_gz_description/models)
