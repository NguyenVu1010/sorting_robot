# CLAUDE.md - Sorting Robot Workspace

## Project Overview

This is a ROS2 Humble workspace for a sorting robot simulation. The robot picks products from a conveyor belt, classifies them by type (color/shape), and places them into the correct sorting bins.

The simulation stack uses RViz for visualization and MoveIt2 for motion planning. There is no Gazebo dependency. Hardware simulation is handled entirely through `mock_components/GenericSystem` with `calculate_dynamics=true`, which provides simulated joint state feedback without a physics engine.

Key technologies:
- **ROS2 Humble** on Ubuntu 22.04
- **MoveIt2** for motion planning (accessed via `pymoveit2` Python API)
- **PyKDL** for Jacobian-based velocity inverse kinematics
- **RViz** for all visualization (markers, TF, robot model)
- **mock_components/GenericSystem** for hardware interface simulation

## Build Commands

```bash
cd /home/nguyen1/workspace/sorting_robot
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
colcon test --packages-select sorting_robot_msgs

# Run with verbose output:
colcon test --packages-select sorting_robot --event-handlers console_direct+
```

## Launch Commands

```bash
# View robot in RViz (URDF visualization only)
ros2 launch sorting_robot_description view_robot.launch.py

# Full system (robot + simulation + control)
ros2 launch sorting_robot bringup.launch.py

# Full system with auto-spawn products
ros2 launch sorting_robot bringup.launch.py auto_spawn:=true
```

## Package Architecture

```
sorting_robot_msgs          # Message/Service/Action definitions (CMake)
sorting_robot_description   # URDF, meshes, RViz, MoveIt configs (CMake)
sorting_robot               # All simulation + control + bringup (Python)
  sorting_robot/
    simulation/             # conveyor, product_manager, scene_builder, marker_utils, product_types
    control/                # velocity_ik, gripper, pick_place, sorting_logic, classify, attached_obj, kdl_utils, pose_utils
  config/
    simulation.yaml         # conveyor + product + scene params
    control.yaml            # velocity_ik + sorting_logic + pick_place + gripper + attached_obj params
    controllers.yaml        # ros2_control controller config
  launch/
    bringup.launch.py       # single launch file (args: auto_spawn, use_rviz, use_moveit)
```

## Dependency Graph

```
sorting_robot_msgs (no deps)
sorting_robot_description (no deps)
sorting_robot -> msgs, description
```

Build order: `sorting_robot_msgs` and `sorting_robot_description` build in parallel as tier 1, then `sorting_robot` as tier 2.

## Code Style Rules

- **Python**: PEP 8 compliance, type hints on all function signatures, docstrings for all public functions and classes
- **XML/YAML**: 2-space indentation consistently
- **Launch files**: Python-based launch files (`.launch.py`), not XML or YAML launch format
- **Node naming**: `snake_case` (e.g., `conveyor_simulation_node`)
- **Topic naming**: `/<package_name>/<topic_name>` (e.g., `/sorting_robot_simulation/conveyor_state`)
- **Frame naming**: `snake_case` for all frames; non-robot frames use `_frame` suffix (e.g., `pick_zone_frame`, `bin_1_frame`)
- **Parameter files**: Merged YAML files per domain (`simulation.yaml`, `control.yaml`), stored in `sorting_robot/config/`

## Architecture Rules

- All nodes use parameter-driven configuration loaded from YAML files. No hardcoded values for tunable parameters.
- Use lifecycle nodes where appropriate (especially simulation nodes that need ordered startup/shutdown).
- Velocity kinematics are computed via PyKDL Jacobian-based solver (`velocity_kinematics_node`), not MoveIt servo.
- The `sorting_logic_node` follows the FSM (Finite State Machine) pattern with states: IDLE, CLASSIFYING, PICKING, PLACING, RETURNING.
- Hardware simulation uses `mock_components/GenericSystem` with `calculate_dynamics=true` to provide realistic joint state feedback.
- MoveIt2 integration is through the `pymoveit2` Python API, not the C++ MoveGroup interface.
- All collision objects (products, bins, table) are managed through the MoveIt planning scene.
