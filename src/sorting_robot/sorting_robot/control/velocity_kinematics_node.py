# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Velocity kinematics node using PyKDL Jacobian-based solver.

Subscribes to desired Cartesian twist commands and publishes
corresponding joint velocity commands.
"""

import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from sorting_robot.control.kdl_utils import twist_to_joint_velocities


class VelocityKinematicsNode(Node):
    """Node that converts Cartesian twists to joint velocities via Jacobian.

    Uses PyKDL to compute the Jacobian and damped pseudoinverse for
    velocity-level inverse kinematics.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the velocity kinematics node."""
        super().__init__('velocity_kinematics_node', **kwargs)

        # Declare parameters
        self.declare_parameter('base_link', 'base_link')
        self.declare_parameter('tip_link', 'link_5')
        self.declare_parameter(
            'joint_names',
            ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5'],
        )
        self.declare_parameter('damping_factor', 0.01)
        self.declare_parameter('max_linear_velocity', 0.5)
        self.declare_parameter('max_angular_velocity', 1.0)
        self.declare_parameter('publish_rate', 100.0)
        self.declare_parameter(
            'joint_velocity_limits',
            [10.0, 10.0, 10.0, 10.0, 10.0],
        )

        # Read parameters
        self._base_link = self.get_parameter(
            'base_link'
        ).get_parameter_value().string_value
        self._tip_link = self.get_parameter(
            'tip_link'
        ).get_parameter_value().string_value
        self._joint_names = self.get_parameter(
            'joint_names'
        ).get_parameter_value().string_array_value
        self._damping = self.get_parameter(
            'damping_factor'
        ).get_parameter_value().double_value
        self._max_linear = self.get_parameter(
            'max_linear_velocity'
        ).get_parameter_value().double_value
        self._max_angular = self.get_parameter(
            'max_angular_velocity'
        ).get_parameter_value().double_value
        publish_rate = self.get_parameter(
            'publish_rate'
        ).get_parameter_value().double_value
        vel_limits = self.get_parameter(
            'joint_velocity_limits'
        ).get_parameter_value().double_array_value
        self._joint_velocity_limits = np.array(vel_limits)

        self._n_joints = len(self._joint_names)
        self._current_positions = np.zeros(self._n_joints)
        self._desired_twist = np.zeros(6)
        self._kdl_chain = None
        self._kdl_solver = None
        self._has_joint_state = False

        # Publishers and subscribers
        self._vel_pub = self.create_publisher(
            Float64MultiArray,
            '/velocity_controller/commands',
            10,
        )
        self._joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            10,
        )
        self._twist_sub = self.create_subscription(
            Twist,
            '/sorting_robot_control/desired_twist',
            self._twist_callback,
            10,
        )

        # Timer
        self._timer = self.create_timer(1.0 / publish_rate, self._control_loop)

        # Try to initialize KDL chain
        self._init_kdl()

        self.get_logger().info(
            f'Velocity kinematics node started: {self._base_link} -> {self._tip_link}'
        )

    def _init_kdl(self) -> None:
        """Initialize the KDL chain and Jacobian solver."""
        try:
            import PyKDL

            # Build 5-DOF chain matching the URDF (1 prismatic + 4 revolute)
            self._kdl_chain = PyKDL.Chain()

            # Joint 1: prismatic Z, origin (0, 0, 0.1175)
            self._kdl_chain.addSegment(PyKDL.Segment(
                PyKDL.Joint(PyKDL.Joint.TransZ),
                PyKDL.Frame(PyKDL.Vector(0.0, 0.0, 0.1175)),
            ))
            # Joint 2: revolute Z, origin (0, 0, 0.0705)
            self._kdl_chain.addSegment(PyKDL.Segment(
                PyKDL.Joint(PyKDL.Joint.RotZ),
                PyKDL.Frame(PyKDL.Vector(0.0, 0.0, 0.0705)),
            ))
            # Joint 3: revolute Z, origin (0, 0, 0.05) rpy(1.5708, 0, -1.5708)
            self._kdl_chain.addSegment(PyKDL.Segment(
                PyKDL.Joint(PyKDL.Joint.RotZ),
                PyKDL.Frame(
                    PyKDL.Rotation.RPY(1.5708, 0.0, -1.5708),
                    PyKDL.Vector(0.0, 0.0, 0.05),
                ),
            ))
            # Joint 4: revolute Z, origin (0.20006, -0.00085, 0.0012)
            self._kdl_chain.addSegment(PyKDL.Segment(
                PyKDL.Joint(PyKDL.Joint.RotZ),
                PyKDL.Frame(PyKDL.Vector(0.20006, -0.00085, 0.0012)),
            ))
            # Joint 5: revolute Z, origin (0.14999, -0.00132, 0.00092)
            self._kdl_chain.addSegment(PyKDL.Segment(
                PyKDL.Joint(PyKDL.Joint.RotZ),
                PyKDL.Frame(PyKDL.Vector(0.14999, -0.00132, 0.00092)),
            ))

            self._kdl_solver = PyKDL.ChainJntToJacSolver(self._kdl_chain)
            self.get_logger().info('KDL chain initialized successfully')

        except ImportError:
            self.get_logger().warn(
                'PyKDL not available. Velocity IK will use identity Jacobian.'
            )
            self._kdl_chain = None
            self._kdl_solver = None

    def _joint_state_callback(self, msg: JointState) -> None:
        """Update current joint positions from joint state message.

        Args:
            msg: Joint state message.
        """
        for i, name in enumerate(self._joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                self._current_positions[i] = msg.position[idx]
        self._has_joint_state = True

    def _twist_callback(self, msg: Twist) -> None:
        """Update desired Cartesian twist.

        Args:
            msg: Desired twist command.
        """
        # Clamp twist to limits
        lin = msg.linear
        ang = msg.angular
        self._desired_twist = np.array([
            np.clip(lin.x, -self._max_linear, self._max_linear),
            np.clip(lin.y, -self._max_linear, self._max_linear),
            np.clip(lin.z, -self._max_linear, self._max_linear),
            np.clip(ang.x, -self._max_angular, self._max_angular),
            np.clip(ang.y, -self._max_angular, self._max_angular),
            np.clip(ang.z, -self._max_angular, self._max_angular),
        ])

    def _control_loop(self) -> None:
        """Compute and publish joint velocities from desired twist."""
        if not self._has_joint_state:
            return

        # Check if twist is near zero
        if np.linalg.norm(self._desired_twist) < 1e-6:
            # Publish zero velocities
            msg = Float64MultiArray()
            msg.data = [0.0] * self._n_joints
            self._vel_pub.publish(msg)
            return

        # Compute Jacobian
        jacobian = self._compute_jacobian()

        # Compute joint velocities
        joint_velocities = twist_to_joint_velocities(
            jacobian,
            self._desired_twist,
            self._damping,
            self._joint_velocity_limits,
        )

        # Publish
        msg = Float64MultiArray()
        msg.data = joint_velocities.tolist()
        self._vel_pub.publish(msg)

    def _compute_jacobian(self) -> np.ndarray:
        """Compute the Jacobian matrix at the current configuration.

        Returns:
            6xN Jacobian matrix.
        """
        if self._kdl_solver is not None:
            try:
                import PyKDL

                q = PyKDL.JntArray(self._n_joints)
                for i in range(self._n_joints):
                    q[i] = self._current_positions[i]

                jac = PyKDL.Jacobian(self._n_joints)
                self._kdl_solver.JntToJac(q, jac)

                # Convert to numpy
                jacobian = np.zeros((6, self._n_joints))
                for i in range(6):
                    for j in range(self._n_joints):
                        jacobian[i, j] = jac[i, j]
                return jacobian
            except Exception as e:
                self.get_logger().warn(f'KDL Jacobian failed: {e}')

        # Fallback: identity-like Jacobian
        return np.eye(6, self._n_joints)


def main(args: list = None) -> None:
    """Run the velocity kinematics node."""
    rclpy.init(args=args)
    node = VelocityKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
