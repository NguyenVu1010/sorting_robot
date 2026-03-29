# CLAUDE.md - Sorting Robot Workspace

## Project Overview

This is a ROS2 Humble workspace for a sorting robot simulation. The robot picks products from a conveyor belt, classifies them by type (color/shape), and places them into the correct sorting bins.

The simulation stack uses RViz for visualization and MoveIt2 for motion planning. There is no Gazebo dependency. Hardware simulation is handled entirely through `mock_components/GenericSystem` with `calculate_dynamics=true`, which provides simulated joint state feedback without a physics engine.

Key technologies:
- **ROS2 Humble** on Ubuntu 22.04
- **MoveIt2** for motion planning (accessed via `pymoveit2` Python API)
- **RViz** for visualization (robot model, MoveIt planning scene)
- **mock_components/GenericSystem** for hardware interface simulation

## Build Commands

```bash
cd /home/nguyenvd/workspace/sorting_robot
colcon build --symlink-install
source install/setup.bash
```

To build a single package:
```bash
colcon build --symlink-install --packages-select <package_name>
```

To build with dependencies:
```bash
colcon build --symlink-install --packages-up-to <package_name>
```

## Test Commands

```bash
colcon test
colcon test-result --verbose

# Single package:
colcon test --packages-select sorting_robot --event-handlers console_direct+
```

## Launch Commands

```bash
# View robot in RViz (URDF visualization only)
ros2 launch sorting_robot_description view_robot.launch.py

# Full system (robot + simulation + control)
ros2 launch sorting_robot bringup.launch.py

# Full system without RViz
ros2 launch sorting_robot bringup.launch.py use_rviz:=false
```

## Package Architecture

```
sorting_robot_description   # URDF, meshes, RViz, MoveIt configs (CMake)
sorting_robot               # Simulation + control (Python) — 2 nodes total
  sorting_robot/
    spawn_objects_node.py     # Spawns products on conveyor as MoveIt collision objects
    sorting_controller_node.py # End-to-end pick-classify-place controller
    control/
      kinematics.py           # ArmKinematics class — analytical 4-DOF IK solver
      bin_allocator.py        # BinAllocator class — grid-based bin slot placement
      mesh_utils.py           # STL → shape_msgs/Mesh loader
  config/
    simulation.yaml           # spawn_objects_node params
    control.yaml              # sorting_controller_node params
    controllers.yaml          # ros2_control controller config
  launch/
    bringup.launch.py         # single launch file (args: use_rviz, use_moveit)
```

## Node Architecture

### spawn_objects_node
- Periodically spawns random products on the conveyor as MoveIt mesh-based collision objects
- Publishes `CollisionObject` ADD/MOVE/REMOVE to `/collision_object` (standard MoveIt2 monitored topic)
- Moves products along Y-axis at configurable speed using `CollisionObject.MOVE`
- Publishes JSON notification on `/sorting_robot/product_ready` when a product enters the pick zone
- Provides `/sorting_robot/pause_conveyor` (`std_srvs/SetBool`) to pause/resume

### sorting_controller_node
- Subscribes to `/sorting_robot/product_ready` for product notifications
- Classifies product by type (inline dict lookup → target bin)
- Uses `pymoveit2.move_to_configuration()` with analytical IK for all TCP motion
- Planning scene management via pymoveit2 API:
  - `allow_collisions()` / `allow_collisions(id, False)` for ACM (via `ApplyPlanningScene` service)
  - `attach_collision_object()` / `detach_collision_object()` (via `/attached_collision_object` topic)
  - `remove_collision_object()` (via `/collision_object` topic)
  - Placed objects re-added via `CollisionObject` ADD to `/collision_object`
- Grid-based placement inside bins with stacking support
- Sequential logic in a worker thread (no FSM, no action servers)

### Inter-node Communication
- `/sorting_robot/product_ready` (`std_msgs/String`, JSON) — spawn → controller
- `/sorting_robot/product_picked` (`std_msgs/String`, object_id) — controller → spawn (removes product from tracking)
- `/sorting_robot/pause_conveyor` (`std_srvs/SetBool`) — controller → spawn
- `/collision_object` (`moveit_msgs/CollisionObject`) — both nodes → MoveIt planning scene monitor
- `/attached_collision_object` (`moveit_msgs/AttachedCollisionObject`) — controller → MoveIt (via pymoveit2)
- `ApplyPlanningScene` service — controller → MoveIt (ACM updates via pymoveit2)

## Dependency Graph

```
sorting_robot_description (no deps)
sorting_robot -> description, pymoveit2, moveit_msgs
```

## Code Style Rules

- **Python**: PEP 8 compliance, type hints on all function signatures, docstrings for all public functions and classes
- **XML/YAML**: 2-space indentation consistently
- **Launch files**: Python-based launch files (`.launch.py`), not XML or YAML launch format
- **Node naming**: `snake_case` (e.g., `spawn_objects_node`)
- **Topic naming**: `/sorting_robot/<topic_name>` (e.g., `/sorting_robot/product_ready`)
- **Frame naming**: `snake_case` for all frames; non-robot frames use `_frame` suffix (e.g., `pick_zone_frame`)
- **Parameter files**: Merged YAML files per domain (`simulation.yaml`, `control.yaml`), stored in `sorting_robot/config/`

## Architecture Rules

- Only two application nodes — one for spawning, one for sorting. Minimize code files.
- All motion uses `pymoveit2` API (`move_to_configuration`, `wait_until_executed`). No custom velocity IK or direct trajectory publishing.
- All collision objects use mesh-based geometry loaded from STL files via `mesh_utils.load_mesh()`. No `SolidPrimitive`.
- Collision objects are published to `/collision_object` topic (standard MoveIt2 monitored interface). Never publish directly to `/planning_scene`.
- Attach/detach uses pymoveit2 API publishing to `/attached_collision_object`. ACM updates use `ApplyPlanningScene` service via pymoveit2.
- Static scene objects (table, bins, conveyor) are defined in URDF with STL meshes. Dynamic objects (products) are spawned at runtime via MoveIt planning scene API.
- Hardware simulation uses `mock_components/GenericSystem` with `calculate_dynamics=true`.
- Inter-node communication uses `std_msgs/String` (JSON) and `std_srvs/SetBool` — no custom message types needed.
- All nodes use parameter-driven configuration loaded from YAML files.
