# IFFS Security Drone

The `main` branch integrates the work packages of the security drone project:

- **Path planning**: KML parsing, geo-to-local conversion, grasp path planner and waypoint publishing
- **Fire detection and tracking**: ArUco and YOLO (Ultralytics) based detection and tracking
- **Person following**: the drone follows a tracked target

Everything runs in ROS2 with PX4.

**TL;DR:** The main PX4 + ROS2 integration is in [`path_control.cpp`](https://github.com/FatimaYousif/IFFS_security_drone/blob/main/path_tracking_sd/src/path_control.cpp).


## Repository structure

Each package has a detailed README.md. However, the summary is below:

| Package | Description |
|---|---|
| `kml_ros2_parsing_sd` | Parses KML files into ROS2 data |
| `geo_to_local_path_sd` | Converts geographic coordinates (lat/lon) to the local frame |
| `grasp_path_planner` | Plans the path (triggered through the `plan` service) |
| `waypoint_publisher` | Publishes waypoints |
| `path_tracking_sd` | Path tracking and control + anomaly response |

Other branches: `precision_landing`, `CARTS_UAV_comm`.

## Requirements

- Ubuntu 22.04 with ROS2 Humble (or Ubuntu 24.04 with Jazzy)
- PX4-Autopilot (SITL with Gazebo, `gz_x500` model) and a matching `px4_msgs` package in your workspace
- Micro XRCE-DDS Agent
- [PX4 ROS 2 Interface Library](https://docs.px4.io/main/en/ros2/px4_ros2_interface_lib) built in your workspace (follow the install steps in the PX4 docs)
- [`ros2_aruco`](https://github.com/JMU-ROBOTICS-VIVA/ros2_aruco) for ArUco marker detection
- [`ultralytics_ros`](https://github.com/Alpaca-zip/ultralytics_ros) and its Python dependencies (`ultralytics`, PyTorch) for YOLO detection and tracking
- RViz2
- Build tools: `colcon`, CMake, a C++17 compiler
