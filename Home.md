# MEPA2002SAR Wiki

Welcome! This wiki explains the system architecture, development workflow, and how to extend the project.

## Quickstart (container workflow)
1. Build and run the container:
   - `make build` (headless)
   - `make up`
   - `make shell`
2. Optional GUI support (RViz/RQt):
   - `make build DESKTOP=1`
   - `make recreate`
   - `make x11`

## Wiki Pages
- [Architecture](Architecture.md)
- [Workspace Layout](Workspace-Layout.md)
- [Setup & Build](Setup.md)
- [Bringup & Launch](Bringup.md)
- [Packages](Packages.md)
- [Simulation Assets](Simulation-Assets.md)
- [Development Guide](Development-Guide.md)

## What this project does
This workspace is a ROS 2 + Gazebo simulation setup with:
- launch files for bringing up a diff-drive robot or an RRBot model
- SDFormat models and Gazebo world definitions
- example Gazebo system plugins
- a simple ROS 2 node that publishes velocity commands

If you are new, start with Architecture and Setup, then Bringup.
