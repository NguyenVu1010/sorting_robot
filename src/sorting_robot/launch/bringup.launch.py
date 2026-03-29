# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Consolidated launch file for the sorting robot system.

Launches robot state publisher, ros2_control controllers, MoveIt
move_group, the spawn objects node, the sorting controller node,
and RViz.
"""

import os

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def _is_package_available(package_name: str) -> bool:
    """Check if a ROS2 package is available."""
    try:
        get_package_share_directory(package_name)
        return True
    except Exception:
        return False


def generate_launch_description() -> LaunchDescription:
    """Generate the consolidated launch description."""
    description_pkg = get_package_share_directory('sorting_robot_description')
    sorting_pkg = get_package_share_directory('sorting_robot')

    has_moveit = _is_package_available('moveit_ros_move_group')

    # ── Arguments ──────────────────────────────────────────────────────
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Launch RViz',
    )
    use_moveit_arg = DeclareLaunchArgument(
        'use_moveit', default_value=str(has_moveit).lower(),
        description='Launch MoveIt move_group',
    )

    use_rviz = LaunchConfiguration('use_rviz')
    use_moveit = LaunchConfiguration('use_moveit')

    # ── Config file paths ──────────────────────────────────────────────
    simulation_yaml = os.path.join(sorting_pkg, 'config', 'simulation.yaml')
    control_yaml = os.path.join(sorting_pkg, 'config', 'control.yaml')
    controllers_yaml = os.path.join(sorting_pkg, 'config', 'controllers.yaml')

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        os.path.join(description_pkg, 'urdf', 'sorting_robot.urdf.xacro'),
    ])

    actions = [use_rviz_arg, use_moveit_arg]

    # ── 1. Robot State Publisher (t=0s) ────────────────────────────────
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(
                robot_description_content, value_type=str,
            ),
        }],
        output='screen',
    ))

    # ── 2. ros2_control controllers (t=1s) ─────────────────────────────
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': ParameterValue(
                robot_description_content, value_type=str,
            )},
            controllers_yaml,
        ],
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '10',
        ],
        output='screen',
    )

    jtc_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_trajectory_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '10',
        ],
        output='screen',
    )

    actions.append(TimerAction(
        period=1.0,
        actions=[control_node, jsb_spawner, jtc_spawner],
    ))

    # ── 3. MoveIt move_group (t=4s) ───────────────────────────────────
    if has_moveit:
        srdf_path = os.path.join(
            description_pkg, 'config', 'sorting_robot.srdf'
        )
        with open(srdf_path, 'r') as f:
            robot_description_semantic_content = f.read()
        robot_description_semantic = {
            'robot_description_semantic': robot_description_semantic_content,
        }

        robot_description = {
            'robot_description': ParameterValue(
                robot_description_content, value_type=str
            ),
        }

        kinematics_yaml_path = os.path.join(
            description_pkg, 'config', 'kinematics.yaml'
        )
        with open(kinematics_yaml_path, 'r') as f:
            kinematics_config = {
                'robot_description_kinematics': yaml.safe_load(f)
            }

        ompl_planning_yaml_path = os.path.join(
            description_pkg, 'config', 'ompl_planning.yaml'
        )
        with open(ompl_planning_yaml_path, 'r') as f:
            ompl_yaml = yaml.safe_load(f)
        ompl_planning_config = {
            'move_group': {
                'planning_plugin': ompl_yaml.pop(
                    'planning_plugin', 'ompl_interface/OMPLPlanner'
                ),
                'request_adapters': ompl_yaml.pop('request_adapters', ''),
                'start_state_max_bounds_error': ompl_yaml.pop(
                    'start_state_max_bounds_error', 0.5
                ),
            },
        }
        ompl_planning_config.update(ompl_yaml)

        joint_limits_yaml_path = os.path.join(
            description_pkg, 'config', 'joint_limits.yaml'
        )
        with open(joint_limits_yaml_path, 'r') as f:
            joint_limits_config = {
                'robot_description_planning': yaml.safe_load(f)
            }

        moveit_controllers_yaml_path = os.path.join(
            description_pkg, 'config', 'moveit_controllers.yaml'
        )
        with open(moveit_controllers_yaml_path, 'r') as f:
            moveit_controllers_config = yaml.safe_load(f)

        trajectory_execution_config = {
            'moveit_manage_controllers': True,
            'trajectory_execution.allowed_execution_duration_scaling': 1.2,
            'trajectory_execution.allowed_goal_duration_margin': 0.5,
            'trajectory_execution.allowed_start_tolerance': 0.01,
            'trajectory_execution.execution_duration_monitoring': True,
        }

        planning_scene_monitor_config = {
            'planning_scene_monitor_options.name': 'planning_scene_monitor',
            'planning_scene_monitor_options.robot_description':
                'robot_description',
            'planning_scene_monitor_options.joint_state_topic':
                '/joint_states',
            'planning_scene_monitor_options.attached_collision_object_topic':
                '/attached_collision_object',
            'planning_scene_monitor_options.publish_planning_scene_topic':
                '/monitored_planning_scene',
            'planning_scene_monitor_options.monitored_planning_scene_topic':
                '/monitored_planning_scene',
            'planning_scene_monitor_options.wait_for_initial_state_timeout':
                10.0,
        }

        move_group_node = Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[
                robot_description,
                robot_description_semantic,
                kinematics_config,
                ompl_planning_config,
                joint_limits_config,
                moveit_controllers_config,
                trajectory_execution_config,
                planning_scene_monitor_config,
                {
                    'use_sim_time': False,
                    'publish_robot_description_semantic': True,
                    'allow_trajectory_execution': True,
                    'capabilities': '',
                    'disable_capabilities': '',
                    'monitor_dynamics': False,
                    'publish_planning_scene': True,
                    'publish_geometry_updates': True,
                    'publish_state_updates': True,
                    'publish_transforms_updates': True,
                    'moveit_controller_manager':
                        'moveit_simple_controller_manager/'
                        'MoveItSimpleControllerManager',
                    'jiggle_fraction': 0.1,
                },
            ],
            condition=IfCondition(use_moveit),
        )

        actions.append(TimerAction(
            period=4.0,
            actions=[move_group_node],
        ))
    else:
        actions.append(LogInfo(
            msg='MoveIt not installed - skipping move_group launch'
        ))

    # ── 4. Spawn objects node (t=6s) ──────────────────────────────────
    spawn_node = Node(
        package='sorting_robot',
        executable='spawn_objects_node',
        name='spawn_objects_node',
        parameters=[simulation_yaml],
        output='screen',
    )

    actions.append(TimerAction(
        period=6.0,
        actions=[spawn_node],
    ))

    # ── 5. Sorting controller node (t=7s) ─────────────────────────────
    controller_node = Node(
        package='sorting_robot',
        executable='sorting_controller_node',
        name='sorting_controller_node',
        parameters=[control_yaml],
        output='screen',
    )

    actions.append(TimerAction(
        period=7.0,
        actions=[controller_node],
    ))

    # ── 6. RViz (t=8s) ────────────────────────────────────────────────
    rviz_params = [
        {'robot_description': ParameterValue(
            robot_description_content, value_type=str,
        )},
        {'use_sim_time': False},
    ]
    if has_moveit:
        rviz_params.insert(1, robot_description_semantic)
        rviz_params.insert(2, kinematics_config)

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=[
            '-d',
            os.path.join(
                description_pkg, 'rviz', 'full_simulation.rviz'
            ),
        ],
        parameters=rviz_params,
        condition=IfCondition(use_rviz),
    )

    actions.append(TimerAction(
        period=8.0,
        actions=[rviz_node],
    ))

    return LaunchDescription(actions)
