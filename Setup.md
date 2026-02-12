# Setup & Build

## Prerequisites
- Docker Engine with Compose plugin (`docker compose`)
- `make`

## Build & run (headless)
```bash
make build
make up
make shell
```

## Optional GUI (desktop tools)
```bash
make build DESKTOP=1
make recreate
make x11
```

## Build the ROS 2 workspace (inside the container)
```bash
colcon build --cmake-args -DBUILD_TESTING=ON
source install/setup.sh
```

## Useful make targets
- `make logs` – follow container logs
- `make restart` – restart container
- `make down` – stop containers

## Dependency tracking helpers
The container image includes helper scripts that record undeclared dependencies:
- `deps-status` – prints a warning if new apt/pip/rosdep packages appear
- `deps-list-*` and `deps-export-*` – list or export new deps
- `rosdep-install` – wrapper that logs rosdep keys for tracking

These scripts live in `scripts/` and are copied into `/usr/local/bin` in the image.
