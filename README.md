# Sorting Robot

ROS2 Humble workspace for a sorting robot that picks products from a conveyor belt and places them into bins based on type (color/shape).

## Architecture

Two application nodes on top of the standard ROS2 + MoveIt2 stack:

- **spawn_objects_node** — periodically spawns products on the conveyor as MoveIt mesh-based collision objects, moves them along the belt, and notifies when a product reaches the pick zone.
- **sorting_controller_node** — receives pick-zone notifications, classifies the product, picks it via suction (MoveIt attach), moves to the target bin, and places it (MoveIt detach). All motion via `pymoveit2`.

Static scene (table, bins, conveyor, sensor) is defined in URDF with STL meshes. Dynamic objects (products) are spawned at runtime via the MoveIt planning scene API using unit STL files scaled to the desired size.

## Quick Start

```bash
# Build
colcon build --symlink-install
source install/setup.bash

# Launch full system
ros2 launch sorting_robot bringup.launch.py

# Launch without RViz
ros2 launch sorting_robot bringup.launch.py use_rviz:=false
```

## Packages

| Package | Type | Description |
|---------|------|-------------|
| `sorting_robot_description` | CMake | URDF, meshes, SRDF, MoveIt configs, RViz configs |
| `sorting_robot` | Python | `spawn_objects_node`, `sorting_controller_node`, control utilities |

## Key Topics

| Topic | Type | Direction |
|-------|------|-----------|
| `/sorting_robot/product_ready` | `std_msgs/String` (JSON) | spawn → controller |
| `/sorting_robot/product_picked` | `std_msgs/String` (object_id) | controller → spawn |
| `/sorting_robot/pause_conveyor` | `std_srvs/SetBool` | controller → spawn |
| `/collision_object` | `moveit_msgs/CollisionObject` | both nodes → MoveIt |
| `/attached_collision_object` | `moveit_msgs/AttachedCollisionObject` | controller → MoveIt |

## Dependencies

- ROS2 Humble
- MoveIt2 (`moveit_ros_move_group`, `moveit_msgs`)
- pymoveit2
- ros2_control (`controller_manager`, `joint_trajectory_controller`)

## Hardware

No physical hardware required. Uses `mock_components/GenericSystem` with `calculate_dynamics=true` for simulated joint feedback.
