# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Gripper controller node.

Provides a service interface for controlling the gripper joint positions.
Supports a 2-finger prismatic gripper (joint_gripper1 + joint_gripper2).
"""

from typing import List

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from sorting_robot_msgs.srv import SetGripperPosition


class GripperControllerNode(Node):
    """Node for controlling the gripper via position commands.

    Provides SetGripperPosition service and publishes position commands
    to the gripper controller for both gripper joints.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the gripper controller node."""
        super().__init__('gripper_controller_node', **kwargs)

        # Declare parameters
        self.declare_parameter(
            'gripper_joints',
            ['joint_gripper1', 'joint_gripper2'],
        )
        self.declare_parameter('open_positions', [-0.02, 0.02])
        self.declare_parameter('closed_positions', [0.0, 0.0])
        self.declare_parameter('grasp_positions', [-0.005, 0.005])
        self.declare_parameter(
            'command_topic', '/gripper_controller/commands'
        )
        self.declare_parameter('state_topic', '/joint_states')
        self.declare_parameter('position_tolerance', 0.002)
        self.declare_parameter('action_timeout', 5.0)

        # Read parameters
        self._gripper_joints = self.get_parameter(
            'gripper_joints'
        ).get_parameter_value().string_array_value
        self._open_positions = self.get_parameter(
            'open_positions'
        ).get_parameter_value().double_array_value
        self._closed_positions = self.get_parameter(
            'closed_positions'
        ).get_parameter_value().double_array_value
        self._grasp_positions = self.get_parameter(
            'grasp_positions'
        ).get_parameter_value().double_array_value
        command_topic = self.get_parameter(
            'command_topic'
        ).get_parameter_value().string_value
        state_topic = self.get_parameter(
            'state_topic'
        ).get_parameter_value().string_value
        self._tolerance = self.get_parameter(
            'position_tolerance'
        ).get_parameter_value().double_value

        self._n_joints = len(self._gripper_joints)
        self._current_positions: List[float] = list(self._open_positions)
        self._target_positions: List[float] = list(self._open_positions)

        # Publisher
        self._cmd_pub = self.create_publisher(
            Float64MultiArray,
            command_topic,
            10,
        )

        # Subscriber
        self._joint_state_sub = self.create_subscription(
            JointState,
            state_topic,
            self._joint_state_callback,
            10,
        )

        # Service
        self._set_pos_srv = self.create_service(
            SetGripperPosition,
            '/sorting_robot_control/set_gripper_position',
            self._set_position_callback,
        )

        self.get_logger().info(
            f'Gripper controller node started with joints: {self._gripper_joints}'
        )

    def _joint_state_callback(self, msg: JointState) -> None:
        """Update current gripper positions from joint state.

        Args:
            msg: Joint state message.
        """
        for i, joint_name in enumerate(self._gripper_joints):
            if joint_name in msg.name:
                idx = msg.name.index(joint_name)
                self._current_positions[i] = msg.position[idx]

    def _set_position_callback(
        self,
        request: SetGripperPosition.Request,
        response: SetGripperPosition.Response,
    ) -> SetGripperPosition.Response:
        """Handle SetGripperPosition service request.

        Args:
            request: Service request with desired position (0.0-1.0).
            response: Service response.

        Returns:
            Populated response.
        """
        # Map 0.0-1.0 to closed-open range for each joint
        normalized = max(0.0, min(1.0, request.position))
        targets = []
        for i in range(self._n_joints):
            target = self._closed_positions[i] + normalized * (
                self._open_positions[i] - self._closed_positions[i]
            )
            targets.append(target)

        self._target_positions = targets

        # Send command
        cmd = Float64MultiArray()
        cmd.data = targets
        self._cmd_pub.publish(cmd)

        response.success = True
        response.message = f'Gripper moving to positions {targets}'
        response.actual_position = normalized

        self.get_logger().info(
            f'Gripper command: {normalized:.2f} -> {targets}'
        )
        return response


def main(args: list = None) -> None:
    """Run the gripper controller node."""
    rclpy.init(args=args)
    node = GripperControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
