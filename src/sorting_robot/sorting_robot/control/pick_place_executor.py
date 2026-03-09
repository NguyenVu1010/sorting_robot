# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Pick and place executor node.

Provides action servers for PickPlace and MoveToNamedPose operations
using pymoveit2 for motion planning.
"""

import time
import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import Pose

from sorting_robot_msgs.action import MoveToNamedPose, PickPlace
from sorting_robot_msgs.srv import SetGripperPosition


class PickPlaceExecutor(Node):
    """Node providing PickPlace and MoveToNamedPose action servers.

    Uses pymoveit2 Python API for motion planning and execution.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the pick/place executor node."""
        super().__init__('pick_place_executor', **kwargs)

        # Declare parameters
        self.declare_parameter('planning_group', 'sorting_arm')
        self.declare_parameter('gripper_group', 'sorting_gripper')
        self.declare_parameter('tip_link', 'link_5')
        self.declare_parameter('approach_distance', 0.05)
        self.declare_parameter('retreat_distance', 0.05)
        self.declare_parameter('velocity_scaling', 0.3)
        self.declare_parameter('acceleration_scaling', 0.3)
        self.declare_parameter('planning_time', 5.0)
        self.declare_parameter('max_retries', 3)

        # Read parameters
        self._planning_group = self.get_parameter(
            'planning_group'
        ).get_parameter_value().string_value
        self._tip_link = self.get_parameter(
            'tip_link'
        ).get_parameter_value().string_value
        self._approach_dist = self.get_parameter(
            'approach_distance'
        ).get_parameter_value().double_value
        self._retreat_dist = self.get_parameter(
            'retreat_distance'
        ).get_parameter_value().double_value
        self._velocity_scaling = self.get_parameter(
            'velocity_scaling'
        ).get_parameter_value().double_value
        self._acceleration_scaling = self.get_parameter(
            'acceleration_scaling'
        ).get_parameter_value().double_value
        self._planning_time = self.get_parameter(
            'planning_time'
        ).get_parameter_value().double_value
        self._max_retries = self.get_parameter(
            'max_retries'
        ).get_parameter_value().integer_value

        self._moveit2 = None
        self._callback_group = ReentrantCallbackGroup()

        # Gripper client
        self._gripper_client = self.create_client(
            SetGripperPosition,
            '/sorting_robot_control/set_gripper_position',
            callback_group=self._callback_group,
        )

        # Action servers
        self._pick_place_server = ActionServer(
            self,
            PickPlace,
            '/sorting_robot_control/pick_place',
            execute_callback=self._execute_pick_place,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group,
        )

        self._move_named_server = ActionServer(
            self,
            MoveToNamedPose,
            '/sorting_robot_control/move_to_named_pose',
            execute_callback=self._execute_move_to_named,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group,
        )

        # Try to init pymoveit2
        self._init_moveit2()

        self.get_logger().info('Pick/place executor started')

    def _init_moveit2(self) -> None:
        """Initialize pymoveit2 MoveIt2 interface."""
        try:
            from pymoveit2 import MoveIt2

            self._moveit2 = MoveIt2(
                node=self,
                joint_names=[
                    'joint_1', 'joint_2', 'joint_3',
                    'joint_4', 'joint_5',
                ],
                base_link_name='base_link',
                end_effector_name=self._tip_link,
                group_name=self._planning_group,
                callback_group=self._callback_group,
            )
            self._moveit2.max_velocity = self._velocity_scaling
            self._moveit2.max_acceleration = self._acceleration_scaling
            self._moveit2.planning_time = self._planning_time
            self.get_logger().info('pymoveit2 initialized')
        except ImportError:
            self.get_logger().warn(
                'pymoveit2 not available. PickPlace actions will fail.'
            )
            self._moveit2 = None

    def _goal_callback(self, goal_request) -> GoalResponse:
        """Accept all goal requests.

        Args:
            goal_request: Action goal request.

        Returns:
            ACCEPT response.
        """
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        """Accept all cancel requests.

        Args:
            goal_handle: Goal handle to cancel.

        Returns:
            ACCEPT response.
        """
        return CancelResponse.ACCEPT

    async def _execute_pick_place(self, goal_handle) -> PickPlace.Result:
        """Execute a pick and place operation.

        Sequence: approach pick -> pick -> close gripper -> retreat ->
        approach place -> place -> open gripper -> retreat.

        Args:
            goal_handle: Action goal handle.

        Returns:
            PickPlace result.
        """
        result = PickPlace.Result()
        start_time = time.time()

        request = goal_handle.request
        pick_pose = request.pick_pose
        place_pose = request.place_pose

        self.get_logger().info(
            f'Executing pick/place for product {request.product_id}'
        )

        if self._moveit2 is None:
            result.success = False
            result.message = 'MoveIt2 not available'
            goal_handle.abort()
            return result

        try:
            # Phase 1: Open gripper
            self._publish_feedback(goal_handle, 'opening_gripper', 0.1)
            await self._set_gripper(1.0)

            # Phase 2: Move to approach pose (above pick)
            self._publish_feedback(goal_handle, 'approaching_pick', 0.2)
            approach_pose = Pose()
            approach_pose.position.x = pick_pose.position.x
            approach_pose.position.y = pick_pose.position.y
            approach_pose.position.z = (
                pick_pose.position.z + self._approach_dist
            )
            approach_pose.orientation = pick_pose.orientation
            self._move_to_pose(approach_pose)

            # Phase 3: Move to pick pose
            self._publish_feedback(goal_handle, 'picking', 0.35)
            self._move_to_pose(pick_pose)

            # Phase 4: Close gripper
            self._publish_feedback(goal_handle, 'grasping', 0.45)
            await self._set_gripper(0.0)

            # Phase 5: Retreat
            self._publish_feedback(goal_handle, 'retreating_pick', 0.55)
            self._move_to_pose(approach_pose)

            # Phase 6: Move to place approach
            self._publish_feedback(goal_handle, 'approaching_place', 0.65)
            place_approach = Pose()
            place_approach.position.x = place_pose.position.x
            place_approach.position.y = place_pose.position.y
            place_approach.position.z = (
                place_pose.position.z + self._retreat_dist
            )
            place_approach.orientation = place_pose.orientation
            self._move_to_pose(place_approach)

            # Phase 7: Move to place pose
            self._publish_feedback(goal_handle, 'placing', 0.8)
            self._move_to_pose(place_pose)

            # Phase 8: Open gripper
            self._publish_feedback(goal_handle, 'releasing', 0.9)
            await self._set_gripper(1.0)

            # Phase 9: Retreat from place
            self._publish_feedback(goal_handle, 'retreating_place', 0.95)
            self._move_to_pose(place_approach)

            result.success = True
            result.message = 'Pick and place completed'
            result.total_time = time.time() - start_time
            goal_handle.succeed()

        except Exception as e:
            result.success = False
            result.message = f'Pick/place failed: {str(e)}'
            result.total_time = time.time() - start_time
            goal_handle.abort()
            self.get_logger().error(f'Pick/place failed: {e}')

        return result

    async def _execute_move_to_named(
        self, goal_handle
    ) -> MoveToNamedPose.Result:
        """Execute a move to named pose action.

        Args:
            goal_handle: Action goal handle.

        Returns:
            MoveToNamedPose result.
        """
        result = MoveToNamedPose.Result()
        start_time = time.time()

        pose_name = goal_handle.request.pose_name
        velocity_scaling = goal_handle.request.velocity_scaling

        self.get_logger().info(f'Moving to named pose: {pose_name}')

        if self._moveit2 is None:
            result.success = False
            result.message = 'MoveIt2 not available'
            goal_handle.abort()
            return result

        try:
            # Apply velocity scaling if provided
            if velocity_scaling > 0.0:
                self._moveit2.max_velocity = velocity_scaling

            # Publish feedback
            feedback = MoveToNamedPose.Feedback()
            feedback.progress = 0.5
            feedback.status_message = f'Planning to {pose_name}'
            goal_handle.publish_feedback(feedback)

            # Move to named configuration
            self._moveit2.move_to_configuration(
                self._get_named_pose_joints(pose_name)
            )
            self._moveit2.wait_until_executed()

            # Restore velocity scaling
            self._moveit2.max_velocity = self._velocity_scaling

            result.success = True
            result.message = f'Reached pose: {pose_name}'
            result.total_time = time.time() - start_time
            goal_handle.succeed()

        except Exception as e:
            result.success = False
            result.message = f'Move failed: {str(e)}'
            result.total_time = time.time() - start_time
            goal_handle.abort()
            self.get_logger().error(f'Move to {pose_name} failed: {e}')

        return result

    def _move_to_pose(self, pose: Pose) -> None:
        """Plan and execute a move to a Cartesian pose.

        Args:
            pose: Target pose.
        """
        if self._moveit2 is None:
            return

        self._moveit2.move_to_pose(
            position=[
                pose.position.x,
                pose.position.y,
                pose.position.z,
            ],
            quat_xyzw=[
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ],
        )
        self._moveit2.wait_until_executed()

    async def _set_gripper(self, position: float) -> None:
        """Send a gripper position command via service.

        Args:
            position: Normalized position (0.0=closed, 1.0=open).
        """
        if not self._gripper_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('Gripper service not available')
            return

        request = SetGripperPosition.Request()
        request.position = position
        future = self._gripper_client.call_async(request)
        await future

    def _publish_feedback(
        self,
        goal_handle,
        phase: str,
        progress: float,
    ) -> None:
        """Publish PickPlace action feedback.

        Args:
            goal_handle: Active goal handle.
            phase: Current phase name.
            progress: Progress fraction (0.0-1.0).
        """
        feedback = PickPlace.Feedback()
        feedback.phase = phase
        feedback.progress = progress
        feedback.status_message = f'Phase: {phase}'
        goal_handle.publish_feedback(feedback)

    def _get_named_pose_joints(self, pose_name: str) -> list:
        """Get joint values for a named pose from SRDF.

        Args:
            pose_name: Name of the pose (e.g. 'home', 'pick_ready').

        Returns:
            List of joint positions.
        """
        # Named poses from SRDF (5-DOF arm: joint_1..joint_5)
        named_poses = {
            'home': [0.0, 0.0, 0.0, 0.0, 0.0],
            'pick_ready': [0.1, 0.0, 1.0, -0.5, 0.0],
            'bin_a': [0.0, 1.5708, 1.0, -0.5, 0.0],
            'bin_b': [0.0, -1.5708, 1.0, -0.5, 0.0],
        }
        return named_poses.get(pose_name, named_poses['home'])


def main(args: list = None) -> None:
    """Run the pick/place executor node."""
    rclpy.init(args=args)
    node = PickPlaceExecutor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
