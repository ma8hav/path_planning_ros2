# mms_path_planning — Monash Motorsport Driverless

> ROS2-based path planning and motion control stack for an autonomous Formula SAE vehicle.

This repository contains the **path planning** and **motion control** modules developed as part of the Monash Motorsport Driverless autonomous driving pipeline. The system processes LiDAR-detected cone positions to generate a drivable path in real time, then produces velocity and steering commands to follow it.

---

## System Overview

```
LiDAR (Livox Horizon-Plus)
        │
        ▼
  [Perception Layer]
        │  /cone_positions (PoseArray)
        ▼
 [mms_path_planning]          ← this repo
        │  /planned_path (Path)
        ▼
 [mms_motion_control]         ← this repo
        │  /cmd_vel (Twist)
        ▼
  [Vehicle / Simulator]
```

---

## Packages

### `mms_path_planning`
Subscribes to detected cone positions and generates a smooth centre-line path using a **midpoint-based algorithm**:
1. Pairs left/right cones by proximity
2. Computes midpoints between each pair
3. Recursively refines midpoints to densify the path
4. Publishes a `nav_msgs/Path` for downstream consumption

### `mms_motion_control`
Implements a **Pure Pursuit** controller:
- Subscribes to `/planned_path`
- Maintains vehicle state (position, heading, velocity)
- Computes steering angle from lookahead geometry
- Publishes `geometry_msgs/Twist` to drive the vehicle

---

## Tech Stack

| Tool | Purpose |
|------|---------|
| ROS2 Humble | Middleware and message passing |
| C++17 | Node implementation |
| Google Test + Mock | Unit testing |
| CMake | Build system |
| Livox Horizon-Plus | LiDAR sensor |
| draw.io | UML class diagrams |

---

## Build & Run

```bash
# Clone into your ROS2 workspace
cd ~/ros2_ws/src
git clone https://github.com/madhav/mms_path_planning.git

# Build
cd ~/ros2_ws
colcon build --packages-select mms_path_planning mms_motion_control

# Source
source install/setup.bash

# Launch
ros2 launch mms_path_planning planning_launch.py
```

---

## Running Tests

```bash
colcon test --packages-select mms_path_planning
colcon test-result --verbose
```

---

## Directory Structure

```
ros2_path_planning/
├── src/
│   ├── mms_path_planning/
│   │   ├── include/mms_path_planning/
│   │   │   └── pathing_algorithm.hpp
│   │   ├── src/
│   │   │   ├── pathing_algorithm.cpp
│   │   │   └── path_planning_node.cpp
│   │   ├── test/
│   │   │   └── test_pathing_algorithm.cpp
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   └── mms_motion_control/
│       ├── include/mms_motion_control/
│       │   └── pure_pursuit.hpp
│       ├── src/
│       │   ├── pure_pursuit.cpp
│       │   └── motion_control_node.cpp
│       ├── CMakeLists.txt
│       └── package.xml
├── config/
│   └── planner_params.yaml
├── docs/
│   ├── uml_path_planning.png
│   └── uml_motion_control.png
└── README.md
```

---

## Results

- Successfully generates real-time paths from noisy cone detections in simulation
- Pure pursuit tracks path with < 0.15 m cross-track error at low speed
- All unit tests passing (sort, filter, midpoint generation)

---

## Author

Madhav — Monash Motorsport Driverless, MEC2402
