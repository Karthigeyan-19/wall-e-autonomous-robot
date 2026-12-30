# WALL-E Inspired Autonomous Mobile Robot

A personal mechanical design and robotics engineering project combining CAD modelling, robot description, simulation and autonomous navigation.

**Author:** Karthigeyan S | Mechanical Engineering, NIT Puducherry | 2026

## Overview

This project explores the development of a tracked mobile robot inspired by WALL-E. The mechanical assembly was designed in SOLIDWORKS, with a body, articulated head and neck, arm and hand mechanisms, and tracked locomotion. The robotics implementation is based on ROS 2 Jazzy and simulated mobile robot navigation.

## Technical scope

| Area | Technologies / features |
|---|---|
| Mechanical design | SOLIDWORKS 2025, part and assembly modelling |
| Locomotion | Tracked chassis and differential-drive configuration |
| Robot description | URDF/Xacro, links, joints and transforms |
| Simulation | Gazebo Sim, RViz2 |
| Navigation | LiDAR sensing, SLAM, Nav2, MPPI controller |
| Robot operation | Teleoperation, robot state publishing and goal-based navigation |

## Repository status

The native CAD files are being published first. The existing ROS 2 simulation workspace, configuration files, demonstrations and reproducible setup instructions will be added in a subsequent update. The repository is not yet a complete runnable simulation package.

## Repository structure

```text
wall-e-autonomous-robot/
├── cad_files/       # Native SOLIDWORKS source models
├── ros2_ws/
│   └── src/         # ROS 2 packages to be imported
├── .gitignore
└── README.md
```

## CAD model

The CAD source includes the robot's mechanical body, head and neck components, arm and hand components, and the associated assembly files.

To explore the model:

1. Download or clone the repository.
2. Keep the original native CAD files together in `cad_files/`.
3. Open the main assembly (`.SLDASM`) in SOLIDWORKS 2025.
4. If prompted for referenced parts, locate them within the CAD directory.

## Next update: ROS 2 integration

The simulation import will include the original robot description, meshes, launch files, controller configuration, mapping and navigation packages as applicable. Build outputs and other generated workspace files will be excluded.

## Scope and attribution

This is an unofficial, fan-inspired engineering project. WALL-E is a character of Disney/Pixar; this repository is not affiliated with or endorsed by them. Only CAD models and other engineering files authored by the project author or otherwise authorized for redistribution should be included. The project is simulation-based; physical hardware performance has not been established.
