# Software Design Document: Sorting Robot Simulation

## Table of Contents

1. [Introduction](#1-introduction)
2. [System Overview](#2-system-overview)
3. [Architecture](#3-architecture)
4. [Package Descriptions](#4-package-descriptions)
5. [Message Definitions](#5-message-definitions)
6. [Node Descriptions](#6-node-descriptions)
7. [Control Architecture](#7-control-architecture)
8. [Simulation Architecture](#8-simulation-architecture)
9. [Configuration](#9-configuration)
10. [Launch Architecture](#10-launch-architecture)
11. [Testing Strategy](#11-testing-strategy)
12. [Future Extensions](#12-future-extensions)

---

## 1. Introduction

### 1.1 Purpose

This document describes the software design for a sorting robot simulation built on ROS2. It covers the system architecture, package structure, node interfaces, message definitions, control strategies, and simulation approach. The document serves as the primary technical reference for development and maintenance of the sorting robot workspace.

### 1.2 Scope

The system provides a full simulation of product sorting on a conveyor belt using a 6-DOF robot arm. The simulation encompasses:

- A conveyor belt that transports products through a pick zone
- Product spawning, tracking, classification, and removal
- Robot arm motion planning and execution for pick-and-place operations
- A finite state machine orchestrating the sorting workflow
- Visualization of the entire scene in RViz

### 1.3 Target Platform

| Component | Version |
|-----------|---------|
| OS | Ubuntu 22.04 LTS (Jammy Jellyfish) |
| ROS Distribution | ROS2 Humble Hawksbill |
| Python | 3.10 |
| MoveIt2 | Humble release |
| Visualization | RViz2 |

### 1.4 Definitions and Abbreviations

| Term | Definition |
|------|-----------|
| DOF | Degrees of Freedom |
| FSM | Finite State Machine |
| IK | Inverse Kinematics |
| TF | Transform (ROS coordinate frame system) |
| URDF | Unified Robot Description Format |
| PyKDL | Python bindings for the Kinematics and Dynamics Library |
| RSP | Robot State Publisher |

---

## 2. System Overview

The sorting robot system simulates an industrial product sorting cell. The major components are:

- **Robot arm**: A custom 6-DOF serial manipulator defined in URDF with a parallel-jaw gripper end effector. The arm is mounted on a fixed base adjacent to a conveyor belt.

- **Conveyor belt**: A simulated linear conveyor that transports products through the robot's workspace. Products enter at one end, pass through a pick zone within the robot's reach, and exit at the other end if not picked.

- **Product classification**: Products are assigned types based on color and shape attributes. The classification system determines which sorting bin each product should be placed in.

- **Sorting bins**: Multiple bins positioned within the robot's workspace, each designated for a specific product type.

- **Simulation approach**: The system uses RViz for all visualization (MarkerArray for conveyor, products, bins, table) and `mock_components/GenericSystem` for hardware interface simulation. There is no physics engine; all motion is purely kinematic.

- **Motion planning**: MoveIt2 handles trajectory planning for the robot arm, accessed through the `pymoveit2` Python API. Velocity-level kinematics for real-time control use a PyKDL Jacobian-based solver.

### 2.1 System Context Diagram

```
+----------------------------------------------------------+
|                    RViz Visualization                     |
+----------------------------------------------------------+
        ^                    ^                    ^
        |                    |                    |
  MarkerArrays          RobotModel              TF
        |                    |                    |
+-------+--------+  +-------+--------+  +-------+--------+
|  Simulation    |  |    Control     |  |   Description  |
|  Nodes         |  |    Nodes       |  |   (URDF/TF)    |
+-------+--------+  +-------+--------+  +-------+--------+
        |                    |                    |
        +--------+-----------+--------------------+
                 |
        +--------+---------+
        |  mock_components  |
        |  GenericSystem    |
        +------------------+
```

---

## 3. Architecture

### 3.1 Package Structure

The workspace is organized into six ROS2 packages:

| Package | Type | Description |
|---------|------|-------------|
| `sorting_robot_msgs` | CMake (rosidl) | Custom message, service, and action definitions |
| `sorting_robot_description` | CMake | URDF/xacro model, meshes, RViz configuration |
| `sorting_robot_moveit_config` | CMake | MoveIt2 configuration (SRDF, kinematics, planning) |
| `sorting_robot_simulation` | Python (ament_python) | Conveyor belt, product management, scene building |
| `sorting_robot_control` | Python (ament_python) | Velocity IK, FSM sorting logic, pick/place execution |
| `sorting_robot_bringup` | CMake | Master launch files, controller configuration |

### 3.2 Communication Architecture

| Source Node | Target Node | Channel | Type | Description |
|-------------|-------------|---------|------|-------------|
| product_manager_node | sorting_logic_node | `/sorting_robot_simulation/product_ready` | Topic (ProductReady) | Notification that a product has entered the pick zone |
| product_manager_node | sorting_logic_node | `/sorting_robot_simulation/products` | Topic (ProductArray) | Current list of all active products |
| conveyor_simulation_node | product_manager_node | `/sorting_robot_simulation/conveyor_state` | Topic (ConveyorState) | Current conveyor belt speed and status |
| sorting_logic_node | (all listeners) | `/sorting_robot_control/sorting_state` | Topic (SortingState) | Current FSM state and active product |
| pick_place_executor | sorting_logic_node | `/sorting_robot_control/pick_place` | Action (PickPlace) | Pick-and-place action execution |
| pick_place_executor | sorting_logic_node | `/sorting_robot_control/move_to_named_pose` | Action (MoveToNamedPose) | Move to a named joint configuration |
| sorting_logic_node | product_manager_node | `/sorting_robot_simulation/get_product_info` | Service (GetProductInfo) | Query product details by ID |
| sorting_logic_node | product_manager_node | `/sorting_robot_simulation/remove_product` | Service (RemoveProduct) | Remove a product from the simulation |
| sorting_logic_node | gripper_controller_node | `/sorting_robot_control/set_gripper_position` | Service (SetGripperPosition) | Open or close the gripper |
| sorting_logic_node | (classifier) | `/sorting_robot_control/classify_product` | Service (ClassifyProduct) | Determine bin assignment for a product |
| sorting_logic_node | scene_builder_node | `/sorting_robot_simulation/get_sorting_bins` | Service (GetSortingBins) | Query available bins and their positions |
| conveyor_simulation_node | (all listeners) | `/sorting_robot_simulation/set_conveyor_speed` | Service (SetConveyorSpeed) | Adjust conveyor belt speed |
| product_manager_node | (all listeners) | `/sorting_robot_simulation/spawn_product` | Service (SpawnProduct) | Spawn a new product on the conveyor |
| velocity_kinematics_node | (controller) | `/velocity_controller/commands` | Topic (Float64MultiArray) | Joint velocity commands |
| attached_object_manager | MoveIt planning scene | `/planning_scene` | Topic (PlanningScene) | Collision object attach/detach |

### 3.3 TF Tree

```
world
 +-- base_link
 |    +-- link1
 |    |    +-- link2
 |    |         +-- link3
 |    |              +-- link4
 |    |                   +-- link5
 |    |                        +-- link6
 |    |                             +-- flange
 |    |                                  +-- gripper_base
 |    |                                       +-- left_finger
 |    |                                       +-- right_finger
 +-- conveyor_frame
 |    +-- pick_zone_frame
 |    +-- product_<id>_frame (dynamic, per product)
 +-- bin_1_frame
 +-- bin_2_frame
 +-- bin_3_frame
 +-- table_frame
```

The `world` frame is the static root. The robot chain (`base_link` through `gripper`) is published by `robot_state_publisher`. Conveyor-related frames and product frames are published by the simulation nodes. Bin and table frames are published by `scene_builder_node`.

---

## 4. Package Descriptions

### 4.1 sorting_robot_msgs

Interface definition package containing all custom message, service, and action types used across the workspace. This package has no dependencies on other workspace packages and is built first. It uses the `rosidl` code generation pipeline to produce Python and C++ bindings from `.msg`, `.srv`, and `.action` files.

### 4.2 sorting_robot_description

Contains the robot's URDF/xacro model, visual and collision meshes, and RViz display configuration. The xacro files are parameterized to support different hardware interface types (mock, real). This package also provides a `view_robot.launch.py` file for standalone URDF inspection in RViz. It has no dependencies on other workspace packages.

### 4.3 sorting_robot_moveit_config

MoveIt2 configuration package generated and customized for the sorting robot. Contains the SRDF (semantic robot description), kinematics solver configuration (KDL), planning pipeline configuration, joint limits, and controller interface mappings. Depends on `sorting_robot_description` for the URDF model.

### 4.4 sorting_robot_simulation

Python package implementing the simulation environment. Contains nodes for conveyor belt simulation, product lifecycle management, and static scene construction. All visualization is achieved through RViz MarkerArray messages and TF broadcasts. Products are tracked as TF frames that translate along the conveyor axis. Depends on `sorting_robot_msgs` for message types.

### 4.5 sorting_robot_control

Python package implementing the robot control logic. Contains the velocity kinematics solver (PyKDL-based), the finite state machine sorting orchestrator, the pick-and-place action server (using pymoveit2), the gripper controller, and the attached object manager. Depends on `sorting_robot_msgs` for message types.

### 4.6 sorting_robot_bringup

Top-level package that provides master launch files and controller configuration YAML files. The main launch file (`sorting_robot_bringup.launch.py`) brings up the entire system in the correct order: URDF processing, robot state publisher, controller manager, controllers, MoveIt, simulation nodes, control nodes, and RViz. Depends on all other packages.

---

## 5. Message Definitions

### 5.1 Messages (msg)

#### Product.msg
```
string id                    # Unique product identifier (e.g., "product_001")
string type                  # Product type (e.g., "red_cube", "blue_sphere")
string color                 # Product color (e.g., "red", "blue", "green")
string shape                 # Product shape (e.g., "cube", "sphere", "cylinder")
geometry_msgs/Pose pose      # Current pose of the product in world frame
float64 size                 # Characteristic size in meters
builtin_interfaces/Time spawn_time  # Time when product was spawned
```

#### ProductArray.msg
```
std_msgs/Header header
sorting_robot_msgs/Product[] products  # Array of all active products
```

#### ProductReady.msg
```
std_msgs/Header header
sorting_robot_msgs/Product product     # The product that entered the pick zone
string pick_frame                      # TF frame to use for picking
```

#### ConveyorState.msg
```
std_msgs/Header header
float64 speed                # Current conveyor speed in m/s
bool running                 # Whether the conveyor is currently moving
float64 belt_position        # Current belt position offset in meters
int32 product_count          # Number of products currently on the belt
```

#### SortingState.msg
```
std_msgs/Header header
string state                 # Current FSM state: IDLE, CLASSIFYING, PICKING, PLACING, RETURNING
string active_product_id     # ID of product currently being sorted (empty if IDLE)
string target_bin            # Target bin for current product (empty if not yet classified)
int32 sorted_count           # Total number of products sorted this session
int32 failed_count           # Total number of failed sorting attempts
```

#### PickPlaceStatus.msg
```
std_msgs/Header header
string phase                 # Current phase: APPROACH, GRASP, LIFT, TRANSPORT, PLACE, RELEASE, RETREAT
float64 progress             # Progress percentage (0.0 to 1.0)
bool success                 # Whether the current phase completed successfully
string message               # Human-readable status message
```

#### SortingBin.msg
```
string bin_id                # Unique bin identifier (e.g., "bin_1")
string product_type          # Product type this bin accepts
geometry_msgs/Pose pose      # Bin pose in world frame
float64 width                # Bin width in meters
float64 depth                # Bin depth in meters
float64 height               # Bin height in meters
int32 capacity               # Maximum number of products
int32 current_count          # Current number of products in the bin
```

### 5.2 Services (srv)

#### GetProductInfo.srv
```
# Request
string product_id            # ID of the product to query
---
# Response
bool success                 # True if product was found
sorting_robot_msgs/Product product  # Product information
string message               # Error message if not found
```

#### RemoveProduct.srv
```
# Request
string product_id            # ID of the product to remove
---
# Response
bool success                 # True if product was removed
string message               # Status or error message
```

#### SpawnProduct.srv
```
# Request
string type                  # Product type to spawn (empty for random)
string color                 # Product color (empty for random)
string shape                 # Product shape (empty for random)
---
# Response
bool success                 # True if product was spawned
string product_id            # ID of the spawned product
string message               # Status or error message
```

#### SetConveyorSpeed.srv
```
# Request
float64 speed                # Desired conveyor speed in m/s
---
# Response
bool success                 # True if speed was set
float64 actual_speed         # Actual speed after clamping to limits
string message               # Status or error message
```

#### SetFrame.srv
```
# Request
string frame_id              # Frame name to set
geometry_msgs/Pose pose      # Desired pose
string parent_frame          # Parent frame ID
---
# Response
bool success                 # True if frame was set
string message               # Status or error message
```

#### SetGripperPosition.srv
```
# Request
float64 position             # Gripper position (0.0 = closed, 1.0 = fully open)
float64 max_effort           # Maximum gripping effort in N
---
# Response
bool success                 # True if gripper reached target position
float64 actual_position      # Actual achieved gripper position
string message               # Status or error message
```

#### ClassifyProduct.srv
```
# Request
sorting_robot_msgs/Product product  # Product to classify
---
# Response
bool success                 # True if classification succeeded
string target_bin_id         # ID of the bin this product should go to
string product_type          # Classified product type
float64 confidence           # Classification confidence (0.0 to 1.0)
string message               # Status or error message
```

#### GetSortingBins.srv
```
# Request
string product_type          # Filter by product type (empty for all bins)
---
# Response
bool success                 # True if bins were retrieved
sorting_robot_msgs/SortingBin[] bins  # Array of matching bins
string message               # Status or error message
```

### 5.3 Actions (action)

#### PickPlace.action
```
# Goal
string product_id            # ID of the product to pick
string pick_frame            # TF frame for the pick pose
string place_frame           # TF frame for the place pose
float64 approach_distance    # Distance to approach from above (meters)
float64 grasp_effort         # Gripping effort in N
---
# Result
bool success                 # True if pick-and-place completed
string product_id            # ID of the product that was sorted
string message               # Status or error message
---
# Feedback
sorting_robot_msgs/PickPlaceStatus status  # Current execution status
```

#### MoveToNamedPose.action
```
# Goal
string pose_name             # Name of the target pose (e.g., "home", "ready", "pick_approach")
float64 velocity_scaling     # Velocity scaling factor (0.0 to 1.0)
float64 acceleration_scaling # Acceleration scaling factor (0.0 to 1.0)
---
# Result
bool success                 # True if pose was reached
string message               # Status or error message
---
# Feedback
float64 progress             # Progress percentage (0.0 to 1.0)
string current_phase         # Current motion phase description
```

---

## 6. Node Descriptions

### 6.1 conveyor_simulation_node

**Package**: `sorting_robot_simulation`
**Purpose**: Simulates conveyor belt motion by publishing a translating TF frame and a MarkerArray visualization at 30 Hz.

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Publisher | `/sorting_robot_simulation/conveyor_state` | ConveyorState | Out |
| Publisher | `/sorting_robot_simulation/conveyor_markers` | visualization_msgs/MarkerArray | Out |
| TF Broadcaster | `conveyor_frame`, `pick_zone_frame` | tf2_msgs/TFMessage | Out |
| Service Server | `/sorting_robot_simulation/set_conveyor_speed` | SetConveyorSpeed | In |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `conveyor_length` | double | 2.0 | Belt length in meters |
| `conveyor_width` | double | 0.3 | Belt width in meters |
| `conveyor_height` | double | 0.8 | Belt height above ground in meters |
| `conveyor_speed` | double | 0.05 | Default belt speed in m/s |
| `max_speed` | double | 0.2 | Maximum allowed belt speed in m/s |
| `pick_zone_offset` | double | 0.5 | Pick zone position along belt from start in meters |
| `update_rate` | double | 30.0 | TF and marker publish rate in Hz |

### 6.2 product_manager_node

**Package**: `sorting_robot_simulation`
**Purpose**: Manages the full product lifecycle including spawning, movement along the conveyor, pick zone detection, and removal.

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Publisher | `/sorting_robot_simulation/products` | ProductArray | Out |
| Publisher | `/sorting_robot_simulation/product_ready` | ProductReady | Out |
| Publisher | `/sorting_robot_simulation/product_markers` | visualization_msgs/MarkerArray | Out |
| Subscriber | `/sorting_robot_simulation/conveyor_state` | ConveyorState | In |
| TF Broadcaster | `product_<id>_frame` (dynamic) | tf2_msgs/TFMessage | Out |
| Service Server | `/sorting_robot_simulation/get_product_info` | GetProductInfo | In |
| Service Server | `/sorting_robot_simulation/remove_product` | RemoveProduct | In |
| Service Server | `/sorting_robot_simulation/spawn_product` | SpawnProduct | In |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `spawn_interval` | double | 5.0 | Time between automatic product spawns in seconds |
| `auto_spawn` | bool | true | Whether to automatically spawn products |
| `max_products` | int | 10 | Maximum concurrent products on the belt |
| `pick_zone_tolerance` | double | 0.05 | Distance threshold for pick zone detection in meters |
| `product_types` | string[] | ["red_cube", "blue_sphere", "green_cylinder"] | Available product types |
| `product_size` | double | 0.04 | Default product size in meters |

### 6.3 scene_builder_node

**Package**: `sorting_robot_simulation`
**Purpose**: Creates the static environment (sorting bins, table, workspace boundaries) as RViz markers and publishes their TF frames.

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Publisher | `/sorting_robot_simulation/scene_markers` | visualization_msgs/MarkerArray | Out |
| TF Static Broadcaster | `bin_*_frame`, `table_frame` | tf2_msgs/TFMessage | Out |
| Service Server | `/sorting_robot_simulation/get_sorting_bins` | GetSortingBins | In |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `num_bins` | int | 3 | Number of sorting bins |
| `bin_positions` | double[][] | [[0.4, -0.3, 0.8], [0.4, 0.0, 0.8], [0.4, 0.3, 0.8]] | Bin center positions [x, y, z] |
| `bin_dimensions` | double[] | [0.15, 0.15, 0.1] | Bin dimensions [width, depth, height] in meters |
| `bin_product_types` | string[] | ["red_cube", "blue_sphere", "green_cylinder"] | Product type assigned to each bin |
| `table_position` | double[] | [0.0, 0.0, 0.4] | Table center position [x, y, z] |
| `table_dimensions` | double[] | [0.8, 1.0, 0.8] | Table dimensions [x, y, z] in meters |

### 6.4 velocity_kinematics_node

**Package**: `sorting_robot_control`
**Purpose**: Provides a PyKDL Jacobian-based velocity inverse kinematics solver. Computes joint velocities from a desired end-effector twist.

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Publisher | `/velocity_controller/commands` | std_msgs/Float64MultiArray | Out |
| Subscriber | `/sorting_robot_control/target_twist` | geometry_msgs/TwistStamped | In |
| Subscriber | `/joint_states` | sensor_msgs/JointState | In |
| Service Server | `/sorting_robot_control/set_frame` | SetFrame | In |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `robot_description_topic` | string | "/robot_description" | Topic for URDF string |
| `base_link` | string | "base_link" | KDL chain base link |
| `tip_link` | string | "flange" | KDL chain tip link |
| `max_joint_velocity` | double | 1.0 | Maximum joint velocity in rad/s |
| `damping` | double | 0.05 | Damped least squares damping factor |
| `update_rate` | double | 100.0 | Control loop rate in Hz |

### 6.5 sorting_logic_node

**Package**: `sorting_robot_control`
**Purpose**: Central orchestrator implementing the sorting FSM. Coordinates classification, pick-and-place execution, and conveyor management.

**FSM States**:
```
IDLE -> CLASSIFYING -> PICKING -> PLACING -> RETURNING -> IDLE
                         |           |
                         v           v
                       (IDLE on failure)
```

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Publisher | `/sorting_robot_control/sorting_state` | SortingState | Out |
| Subscriber | `/sorting_robot_simulation/product_ready` | ProductReady | In |
| Subscriber | `/sorting_robot_simulation/products` | ProductArray | In |
| Action Client | `/sorting_robot_control/pick_place` | PickPlace | Out |
| Action Client | `/sorting_robot_control/move_to_named_pose` | MoveToNamedPose | Out |
| Service Client | `/sorting_robot_simulation/get_product_info` | GetProductInfo | Out |
| Service Client | `/sorting_robot_simulation/remove_product` | RemoveProduct | Out |
| Service Client | `/sorting_robot_control/classify_product` | ClassifyProduct | Out |
| Service Client | `/sorting_robot_simulation/get_sorting_bins` | GetSortingBins | Out |
| Service Client | `/sorting_robot_simulation/set_conveyor_speed` | SetConveyorSpeed | Out |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `home_pose_name` | string | "home" | Named pose to return to after sorting |
| `max_retries` | int | 2 | Maximum pick attempts before skipping a product |
| `pause_conveyor_on_pick` | bool | true | Whether to stop the conveyor during picking |
| `classification_timeout` | double | 5.0 | Timeout for classification service call in seconds |
| `action_timeout` | double | 30.0 | Timeout for pick/place action in seconds |

### 6.6 pick_place_executor

**Package**: `sorting_robot_control`
**Purpose**: Action server that executes pick-and-place motions using the `pymoveit2` Python API. Handles approach, grasp, lift, transport, place, release, and retreat phases.

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Action Server | `/sorting_robot_control/pick_place` | PickPlace | In |
| Action Server | `/sorting_robot_control/move_to_named_pose` | MoveToNamedPose | In |
| Service Client | `/sorting_robot_control/set_gripper_position` | SetGripperPosition | Out |
| TF Listener | (all frames) | tf2_msgs/TFMessage | In |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `planning_group` | string | "arm" | MoveIt planning group name |
| `velocity_scaling` | double | 0.3 | Default velocity scaling factor |
| `acceleration_scaling` | double | 0.3 | Default acceleration scaling factor |
| `approach_distance` | double | 0.1 | Default approach distance in meters |
| `lift_distance` | double | 0.15 | Lift distance after grasp in meters |
| `retreat_distance` | double | 0.1 | Retreat distance after place in meters |
| `planning_time` | double | 5.0 | Maximum planning time in seconds |
| `num_planning_attempts` | int | 5 | Number of planning attempts |
| `goal_tolerance` | double | 0.01 | Goal position tolerance in meters |

### 6.7 gripper_controller_node

**Package**: `sorting_robot_control`
**Purpose**: Provides a service interface for opening and closing the robot's gripper. Commands the gripper joint through the appropriate controller.

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Service Server | `/sorting_robot_control/set_gripper_position` | SetGripperPosition | In |
| Publisher | `/gripper_controller/commands` | std_msgs/Float64MultiArray | Out |
| Subscriber | `/joint_states` | sensor_msgs/JointState | In |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `open_position` | double | 0.04 | Gripper open position in meters |
| `closed_position` | double | 0.0 | Gripper closed position in meters |
| `default_effort` | double | 10.0 | Default grip effort in N |
| `action_timeout` | double | 5.0 | Timeout for gripper motion in seconds |
| `gripper_joint` | string | "gripper_joint" | Name of the gripper joint |

### 6.8 attached_object_manager

**Package**: `sorting_robot_control`
**Purpose**: Manages MoveIt collision objects for grasped products. When the gripper grasps a product, this node attaches the product's collision geometry to the end effector link. When released, it detaches the object.

| Interface | Name | Type | Direction |
|-----------|------|------|-----------|
| Publisher | `/planning_scene` | moveit_msgs/PlanningScene | Out |
| Subscriber | `/sorting_robot_control/sorting_state` | SortingState | In |
| Service Client | `/sorting_robot_simulation/get_product_info` | GetProductInfo | Out |
| TF Listener | (all frames) | tf2_msgs/TFMessage | In |

**Parameters**:
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `attach_link` | string | "gripper_base" | Link to attach collision objects to |
| `touch_links` | string[] | ["left_finger", "right_finger", "gripper_base"] | Links allowed to touch the attached object |
| `collision_padding` | double | 0.005 | Padding around collision geometry in meters |

---

## 7. Control Architecture

### 7.1 Control Modes

The system supports two control modes, selectable based on the task:

#### 7.1.1 MoveIt Trajectory Control

Used for: Point-to-point motions (pick approach, place, home return).

- **Controller**: `JointTrajectoryController` (joint_trajectory_controller/JointTrajectoryController)
- **Interface**: Joint trajectory action interface
- **Planner**: MoveIt2 OMPL-based planning pipeline
- **API**: `pymoveit2` Python API for plan-and-execute

#### 7.1.2 Velocity Kinematics Control

Used for: Real-time Cartesian velocity control (fine approach, tracking).

- **Controller**: `JointGroupVelocityController` (forward_command_controller/ForwardCommandController)
- **Interface**: Float64MultiArray velocity commands
- **Solver**: PyKDL Jacobian-based damped least squares IK

### 7.2 Controller Switching

Controller switching is managed through the `controller_manager` service interface:

```
ros2 control switch_controllers
  --activate joint_trajectory_controller
  --deactivate velocity_controller
```

The `pick_place_executor` node handles switching automatically during execution. Trajectory control is the default active mode. Velocity control is activated only when needed for fine Cartesian motions.

### 7.3 Hardware Simulation

The robot hardware is simulated using `mock_components/GenericSystem`:

```xml
<ros2_control name="sorting_robot_system" type="system">
  <hardware>
    <plugin>mock_components/GenericSystem</plugin>
    <param name="calculate_dynamics">true</param>
    <param name="mock_sensor_commands">false</param>
  </hardware>
  <!-- joint definitions -->
</ros2_control>
```

With `calculate_dynamics=true`, the mock system integrates velocity commands to produce position feedback, providing realistic joint state behavior without a physics engine.

### 7.4 Controller Configuration

Controllers are defined in a YAML configuration file loaded by the controller manager:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    joint_trajectory_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    velocity_controller:
      type: forward_command_controller/ForwardCommandController
    gripper_controller:
      type: forward_command_controller/ForwardCommandController
```

---

## 8. Simulation Architecture

### 8.1 Conveyor Belt Simulation

The conveyor belt is a purely kinematic simulation:

- **Visualization**: A set of RViz Markers (CUBE for belt surface, LINE_STRIP for belt edges) published as a MarkerArray at 30 Hz. The belt surface texture is simulated by animating marker UV offsets.
- **TF**: The `conveyor_frame` is static, placed at the belt origin. The `pick_zone_frame` is a static child of `conveyor_frame`, offset to the pick location.
- **Motion**: Belt motion is represented by a continuously incrementing `belt_position` value in the ConveyorState message. Products use this value to compute their position along the belt.

### 8.2 Product Simulation

Products are simulated as individual entities:

- **TF Frames**: Each product has its own TF frame (`product_<id>_frame`) published as a child of `conveyor_frame`. The frame translates along the belt X-axis based on the conveyor speed and the product's time on the belt.
- **Visualization**: Each product is rendered as a shape-appropriate marker (CUBE, SPHERE, CYLINDER) with the correct color and size.
- **Pick Zone Detection**: When a product's position along the belt falls within the `pick_zone_tolerance` of the pick zone, a `ProductReady` message is published.
- **Lifecycle**: Products are spawned at the belt entry point (either automatically at `spawn_interval` or via the `SpawnProduct` service), move along the belt, and are either picked by the robot or removed when they reach the belt exit.

### 8.3 Scene Simulation

The static environment is built by `scene_builder_node`:

- **Sorting Bins**: Rendered as open-top box markers (LINE_LIST or CUBE markers). Each bin has a static TF frame and a collision object in the MoveIt planning scene.
- **Table**: A CUBE marker representing the robot's mounting table, also added as a collision object.
- **Workspace Boundaries**: Optional invisible collision planes to prevent the robot from planning into unreachable regions.

### 8.4 No Physics

The simulation is entirely kinematic. There is no gravity, no contact forces, no inertia simulation. Products "stick" to the gripper via collision object attachment in MoveIt rather than through simulated grasp physics. This approach keeps the system lightweight and focused on the control logic and motion planning.

---

## 9. Configuration

### 9.1 Configuration Files

| File | Package | Description |
|------|---------|-------------|
| `controllers.yaml` | sorting_robot_bringup | Controller manager and controller parameters |
| `sorting_robot.urdf.xacro` | sorting_robot_description | Parameterized robot model |
| `sorting_robot.srdf` | sorting_robot_moveit_config | Semantic robot description (groups, poses, collisions) |
| `kinematics.yaml` | sorting_robot_moveit_config | MoveIt kinematics solver configuration |
| `ompl_planning.yaml` | sorting_robot_moveit_config | OMPL planner configuration |
| `joint_limits.yaml` | sorting_robot_moveit_config | Joint velocity and acceleration limits for MoveIt |
| `moveit_controllers.yaml` | sorting_robot_moveit_config | MoveIt controller interface mapping |
| `conveyor_params.yaml` | sorting_robot_simulation | Conveyor simulation parameters |
| `product_params.yaml` | sorting_robot_simulation | Product types, sizes, and spawn settings |
| `scene_params.yaml` | sorting_robot_simulation | Bin positions, table geometry, workspace layout |
| `sorting_logic_params.yaml` | sorting_robot_control | FSM behavior, timeouts, retry settings |
| `velocity_ik_params.yaml` | sorting_robot_control | Velocity kinematics solver parameters |
| `pick_place_params.yaml` | sorting_robot_control | Pick/place approach distances and tolerances |

### 9.2 Key Parameter Groups

#### Controller Parameters (controllers.yaml)
```yaml
controller_manager:
  ros__parameters:
    update_rate: 100

joint_trajectory_controller:
  ros__parameters:
    joints:
      - joint_1
      - joint_2
      - joint_3
      - joint_4
      - joint_5
      - joint_6
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity

velocity_controller:
  ros__parameters:
    joints:
      - joint_1
      - joint_2
      - joint_3
      - joint_4
      - joint_5
      - joint_6
    interface_name: velocity

gripper_controller:
  ros__parameters:
    joints:
      - gripper_joint
    interface_name: position
```

#### Sorting Logic Parameters (sorting_logic_params.yaml)
```yaml
sorting_logic_node:
  ros__parameters:
    home_pose_name: "home"
    max_retries: 2
    pause_conveyor_on_pick: true
    classification_timeout: 5.0
    action_timeout: 30.0
```

---

## 10. Launch Architecture

### 10.1 Launch Order

The system launches in a specific order to ensure dependencies are satisfied:

```
1. xacro processing          # Generate URDF from xacro
2. robot_state_publisher      # Publish robot model and TF
3. controller_manager         # Start ros2_control with mock hardware
4. joint_state_broadcaster    # Spawn joint state broadcaster
5. joint_trajectory_controller # Spawn trajectory controller
6. velocity_controller         # Spawn velocity controller (inactive)
7. gripper_controller          # Spawn gripper controller
8. move_group                  # Start MoveIt2 move_group node
9. scene_builder_node          # Build static environment
10. conveyor_simulation_node   # Start conveyor simulation
11. product_manager_node       # Start product management
12. velocity_kinematics_node   # Start velocity IK solver
13. attached_object_manager    # Start collision object manager
14. gripper_controller_node    # Start gripper service interface
15. pick_place_executor        # Start pick/place action server
16. sorting_logic_node         # Start sorting FSM orchestrator
17. rviz2                      # Launch RViz with saved configuration
```

### 10.2 Launch File Hierarchy

```
sorting_robot_bringup/
  launch/
    sorting_robot_bringup.launch.py     # Master launch: full system
    sorting_demo.launch.py              # Demo: full system + auto-spawn
  |
  +-- includes (via IncludeLaunchDescription):
      |
      sorting_robot_description/
        launch/
          view_robot.launch.py          # Standalone URDF viewer
          rsp.launch.py                 # Robot state publisher only
      |
      sorting_robot_moveit_config/
        launch/
          move_group.launch.py          # MoveIt move_group node
          moveit_rviz.launch.py         # MoveIt RViz configuration
      |
      sorting_robot_bringup/
        launch/
          controllers.launch.py         # Controller manager + spawners
          simulation.launch.py          # All simulation nodes
          control.launch.py             # All control nodes
```

### 10.3 Launch File Details

**sorting_robot_bringup.launch.py** (master):
- Accepts launch arguments: `use_sim_time`, `rviz_config`, `auto_spawn`
- Includes `rsp.launch.py` to start robot state publisher
- Includes `controllers.launch.py` to start controller manager and spawn controllers
- Includes `move_group.launch.py` to start MoveIt2
- Includes `simulation.launch.py` to start simulation nodes
- Includes `control.launch.py` to start control nodes
- Launches RViz with the workspace display configuration

**sorting_demo.launch.py**:
- Includes `sorting_robot_bringup.launch.py` with `auto_spawn:=true`
- Optionally overrides product spawn interval for faster demonstrations

---

## 11. Testing Strategy

### 11.1 Unit Tests

Unit tests validate pure library functions that have no ROS2 node dependencies:

| Test Target | Package | Description |
|-------------|---------|-------------|
| KDL solver functions | sorting_robot_control | Jacobian computation, damped least squares, joint limit clamping |
| Marker factory functions | sorting_robot_simulation | Marker creation helpers (correct types, colors, scales) |
| Math utility functions | sorting_robot_control | Pose interpolation, quaternion operations, distance calculations |
| Product type definitions | sorting_robot_simulation | Product classification rules, color-shape-bin mappings |
| FSM state transitions | sorting_robot_control | Valid/invalid state transition logic |

Framework: `pytest` with `colcon test`.

### 11.2 Integration Tests

Integration tests verify inter-node communication and system behavior:

| Test Target | Package | Description |
|-------------|---------|-------------|
| Message serialization | sorting_robot_msgs | All custom messages serialize/deserialize correctly |
| TF tree completeness | sorting_robot_bringup | All expected frames exist and are connected |
| Service call round-trip | sorting_robot_simulation | Services respond correctly to valid/invalid requests |
| Action server lifecycle | sorting_robot_control | Actions accept goals, provide feedback, return results |
| Controller loading | sorting_robot_bringup | All controllers load and activate without errors |

Framework: `launch_testing` with `pytest`.

### 11.3 System Tests

System tests validate the full bringup and end-to-end workflow:

| Test Target | Package | Description |
|-------------|---------|-------------|
| Full bringup | sorting_robot_bringup | All nodes start, no crashes, all topics/services available |
| Sorting cycle | sorting_robot_bringup | Product spawns, is classified, picked, placed, and removed |
| Error recovery | sorting_robot_bringup | System recovers from failed picks and invalid products |

Framework: `launch_testing` with `pytest`.

### 11.4 Running Tests

```bash
# All tests
colcon test
colcon test-result --verbose

# Single package
colcon test --packages-select sorting_robot_msgs
colcon test-result --verbose --packages-select sorting_robot_msgs

# Verbose output during test execution
colcon test --packages-select sorting_robot_control --event-handlers console_direct+
```

---

## 12. Future Extensions

### 12.1 Gazebo Integration

Replace the kinematic-only simulation with a Gazebo physics simulation:
- Add Gazebo-specific URDF tags (inertials, friction, sensors)
- Replace `mock_components/GenericSystem` with `gz_ros2_control`
- Add contact/force sensing for grasp validation
- Simulate conveyor belt physics

### 12.2 Real Hardware Support

Adapt the system for physical robot hardware:
- Replace mock hardware plugin with real robot driver (e.g., `ros2_control` hardware interface for UR, Kinova, or custom arm)
- Calibrate kinematic model to physical robot
- Tune motion planning parameters for real dynamics
- Add safety constraints and emergency stop handling

### 12.3 Computer Vision for Product Classification

Replace the attribute-based classification with camera-based perception:
- Add RGB-D camera simulation (or real camera driver)
- Implement object detection (YOLO, SSD, or similar)
- Train classification model on product images
- Replace `ClassifyProduct` service with vision pipeline

### 12.4 Multiple Robot Arms

Scale the system to support multiple cooperating robots:
- Namespace all nodes and topics per robot
- Add shared workspace collision avoidance
- Implement task allocation and scheduling
- Support handoff between robots

### 12.5 Dynamic Bin Assignment

Extend the sorting logic for flexible bin management:
- Bins can be reassigned to different product types at runtime
- Overflow handling when bins reach capacity
- Priority-based sorting rules
- Bin replacement notification and workflow pausing
