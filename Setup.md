# Setup

## Prerequisites

- Docker Engine with Compose plugin
- `make`
- (real robot only) MOLA-LO apt packages — pulled during `make build`

## Container workflow

```bash
make build       # build the Docker image (ros2-pi:jazzy-desktop)
make up          # start the container via compose.yml
make shell       # exec a bash shell as ubuntu inside the container
```

Inside the container:

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
source install/setup.sh
```

`make shell` grants write access to `/dev/i2c-1`, `/dev/i2c-4`, and `/sys/class/pwm/pwmchip1/` so hardware nodes can open their devices. Source: `Makefile` lines 21-27.

## GUI (optional)

```bash
make build DESKTOP=1   # build with a desktop layer
make x11               # copy X11 auth cookies from the Pi SSH session
make recreate          # restart container with the new config
```

`make x11` copies `~/.Xauthority` cookies into `~/.docker.xauth` for the container. Run from the Pi user, not root. Source: `Makefile` lines 39-55.

## Simulation

Edit `src/gregor_bringup/config/IRL/3d_mapping.yaml` and set `sim: true`, then:

```bash
ros2 launch gregor_bringup 3dMapping.launch.py
```

This starts Gazebo Harmonic, spawns Gregor at (2.0, 0.0, 0.05 m), starts the lidar3d + EKF + MOLA-LO stack, opens RViz, and begins a rosbag recording. The `sim:` flag is read at launch-evaluation time — changing it requires restarting the launch. Source: `src/gregor_bringup/launch/3dMapping.launch.py` lines 69-75.

To record a bag without running live MOLA-LO (for later offline reprocessing):

```bash
ros2 launch gregor_bringup 3dMapping.launch.py enable_mola:=false record_bag:=true
```

## Real robot

```bash
ros2 launch gregor_bringup 3dMapping.launch.py   # primary; sim: false in YAML
# or
ros2 launch gregor_bringup gregor_real.launch.py  # includes Nav2 + SLAM toolbox
```

Real-robot hardware requirements:

| Device | Default path | Node |
|---|---|---|
| LD06 LiDAR | `/dev/ttyAMA0` | `ldlidar` |
| Tilt encoder ESP32 | `/dev/ttyAMA1` @ 921600 | `lidar3d` |
| Motor controller ESP32 | `/dev/ttyUSB0` @ 921600 | `allocator` |
| BNO085 IMU | I²C bus 4 | `IMU` |

## MOLA-LO package check

```bash
ros2 pkg prefix mola_lidar_odometry
```

If this fails, the MOLA PPA packages were not installed into the image. The Dockerfile must include `mola-lidar-odometry`, `mola-state-estimation-simple`, and `mola-viz` from the upstream MOLA apt PPA.

## Related pages

| Page | Relation |
|---|---|
| [Workspace Layout](Workspace-Layout) | repo tree explained |
| [Bringup Launch Files](Bringup-Launch-Files) | all launch arguments |
| [Bringup Configuration Files](Bringup-Configuration-Files) | YAML config reference |
| [Hardware Firmware](Hardware-Firmware) | flashing the two ESP32s |
| [MolaLo Offline Mapping](MolaLo-Offline-Mapping) | replaying bags with `mola-map.sh` |
