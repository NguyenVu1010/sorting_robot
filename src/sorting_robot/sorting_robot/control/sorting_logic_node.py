# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Sorting logic FSM node.

Implements the finite state machine for the sorting workflow:
IDLE -> CLASSIFYING -> PICKING -> PLACING -> RETURNING -> IDLE.
"""

from enum import IntEnum
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from sorting_robot_msgs.action import MoveToNamedPose, PickPlace
from sorting_robot_msgs.msg import ProductReady, SortingState
from sorting_robot_msgs.srv import ClassifyProduct, GetProductInfo


class State(IntEnum):
    """FSM states matching SortingState message constants."""

    IDLE = 0
    WAITING_FOR_PRODUCT = 1
    CLASSIFYING = 2
    PICKING = 3
    PLACING = 4
    RETURNING_HOME = 5
    ERROR = 6


class SortingLogicNode(Node):
    """FSM node that orchestrates the sorting workflow.

    Transitions: IDLE -> CLASSIFYING -> PICKING -> PLACING ->
    RETURNING -> IDLE.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the sorting logic node."""
        super().__init__('sorting_logic_node', **kwargs)

        # Declare parameters
        self.declare_parameter('home_pose_name', 'home')
        self.declare_parameter('pick_ready_pose_name', 'pick_ready')
        self.declare_parameter('classification_timeout', 5.0)
        self.declare_parameter('pick_place_timeout', 30.0)
        self.declare_parameter('return_timeout', 15.0)
        self.declare_parameter('idle_check_rate', 2.0)

        # Read parameters
        self._home_pose = self.get_parameter(
            'home_pose_name'
        ).get_parameter_value().string_value
        self._pick_ready_pose = self.get_parameter(
            'pick_ready_pose_name'
        ).get_parameter_value().string_value
        idle_rate = self.get_parameter(
            'idle_check_rate'
        ).get_parameter_value().double_value

        self._state = State.IDLE
        self._current_product_id: Optional[str] = None
        self._current_product_ready: Optional[ProductReady] = None
        self._assigned_bin: Optional[str] = None
        self._callback_group = ReentrantCallbackGroup()

        # State publisher
        self._state_pub = self.create_publisher(
            SortingState,
            '/sorting_robot_control/sorting_state',
            10,
        )

        # Product ready subscriber
        self._product_ready_sub = self.create_subscription(
            ProductReady,
            '/sorting_robot_simulation/product_ready',
            self._product_ready_callback,
            10,
        )

        # Service clients
        self._classify_client = self.create_client(
            ClassifyProduct,
            '/sorting_robot_control/classify_product',
            callback_group=self._callback_group,
        )
        self._product_info_client = self.create_client(
            GetProductInfo,
            '/sorting_robot_simulation/get_product_info',
            callback_group=self._callback_group,
        )

        # Action clients
        self._pick_place_client = ActionClient(
            self,
            PickPlace,
            '/sorting_robot_control/pick_place',
            callback_group=self._callback_group,
        )
        self._move_named_client = ActionClient(
            self,
            MoveToNamedPose,
            '/sorting_robot_control/move_to_named_pose',
            callback_group=self._callback_group,
        )

        # FSM timer
        self._timer = self.create_timer(
            1.0 / idle_rate,
            self._fsm_tick,
            callback_group=self._callback_group,
        )

        self.get_logger().info('Sorting logic node started (state: IDLE)')

    def _set_state(self, new_state: State) -> None:
        """Transition to a new FSM state.

        Args:
            new_state: Target state.
        """
        old_state = self._state
        self._state = new_state
        self.get_logger().info(
            f'FSM transition: {State(old_state).name} -> {State(new_state).name}'
        )
        self._publish_state()

    def _publish_state(self) -> None:
        """Publish the current sorting state."""
        msg = SortingState()
        msg.state = int(self._state)
        self._state_pub.publish(msg)

    def _product_ready_callback(self, msg: ProductReady) -> None:
        """Handle product ready notification.

        Args:
            msg: ProductReady message.
        """
        if self._state == State.IDLE:
            self._current_product_ready = msg
            self._current_product_id = msg.product.id
            self.get_logger().info(
                f'Product ready: {self._current_product_id}'
            )

    def _fsm_tick(self) -> None:
        """Execute one FSM tick."""
        self._publish_state()

        if self._state == State.IDLE:
            self._handle_idle()
        elif self._state == State.CLASSIFYING:
            self._handle_classifying()
        elif self._state == State.PICKING:
            pass  # Handled by action callback
        elif self._state == State.PLACING:
            pass  # Handled by action callback
        elif self._state == State.RETURNING_HOME:
            pass  # Handled by action callback

    def _handle_idle(self) -> None:
        """Handle IDLE state: wait for product ready."""
        if self._current_product_ready is not None:
            self._set_state(State.CLASSIFYING)

    def _handle_classifying(self) -> None:
        """Handle CLASSIFYING state: classify the product."""
        if self._current_product_id is None:
            self._set_state(State.IDLE)
            return

        if not self._classify_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Classify service not available')
            return

        # Get product info
        if not self._product_info_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Product info service not available')
            return

        info_request = GetProductInfo.Request()
        info_request.product_id = self._current_product_id
        info_future = self._product_info_client.call_async(info_request)
        info_future.add_done_callback(self._on_product_info_received)

    def _on_product_info_received(self, future) -> None:
        """Handle product info response and request classification.

        Args:
            future: Future with GetProductInfo response.
        """
        try:
            result = future.result()
            if not result.success:
                self.get_logger().error(
                    f'Failed to get product info: {result.message}'
                )
                self._reset_to_idle()
                return

            # Request classification
            classify_request = ClassifyProduct.Request()
            classify_request.product = result.product
            classify_future = self._classify_client.call_async(
                classify_request
            )
            classify_future.add_done_callback(self._on_classification_received)

        except Exception as e:
            self.get_logger().error(f'Product info call failed: {e}')
            self._reset_to_idle()

    def _on_classification_received(self, future) -> None:
        """Handle classification response and start picking.

        Args:
            future: Future with ClassifyProduct response.
        """
        try:
            result = future.result()
            if not result.success:
                self.get_logger().error(
                    f'Classification failed: {result.message}'
                )
                self._reset_to_idle()
                return

            self._assigned_bin = result.assigned_bin
            self.get_logger().info(
                f'Product classified -> {self._assigned_bin} '
                f'({result.classification}, conf={result.confidence:.2f})'
            )

            # Start pick and place
            self._start_pick_place()

        except Exception as e:
            self.get_logger().error(f'Classification call failed: {e}')
            self._reset_to_idle()

    def _start_pick_place(self) -> None:
        """Start the pick and place action."""
        if self._current_product_ready is None or self._assigned_bin is None:
            self._reset_to_idle()
            return

        self._set_state(State.PICKING)

        if not self._pick_place_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('PickPlace action server not available')
            self._set_state(State.ERROR)
            return

        goal = PickPlace.Goal()
        goal.product_id = self._current_product_id or ''
        goal.pick_pose = self._current_product_ready.pick_pose
        goal.place_pose = self._current_product_ready.pick_pose  # Placeholder
        goal.bin_id = self._assigned_bin

        send_future = self._pick_place_client.send_goal_async(
            goal, feedback_callback=self._pick_place_feedback
        )
        send_future.add_done_callback(self._on_pick_place_accepted)

    def _pick_place_feedback(self, feedback_msg) -> None:
        """Handle pick/place feedback.

        Args:
            feedback_msg: Feedback message.
        """
        feedback = feedback_msg.feedback
        self.get_logger().debug(
            f'PickPlace progress: {feedback.progress:.0%} - {feedback.phase}'
        )
        if feedback.phase.startswith('placing'):
            if self._state != State.PLACING:
                self._set_state(State.PLACING)

    def _on_pick_place_accepted(self, future) -> None:
        """Handle pick/place goal acceptance.

        Args:
            future: Future with goal handle.
        """
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('PickPlace goal rejected')
            self._reset_to_idle()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_pick_place_done)

    def _on_pick_place_done(self, future) -> None:
        """Handle pick/place completion.

        Args:
            future: Future with result.
        """
        try:
            result = future.result().result
            if result.success:
                self.get_logger().info(
                    f'PickPlace completed in {result.total_time:.1f}s'
                )
                self._return_home()
            else:
                self.get_logger().error(
                    f'PickPlace failed: {result.message}'
                )
                self._set_state(State.ERROR)
        except Exception as e:
            self.get_logger().error(f'PickPlace result error: {e}')
            self._set_state(State.ERROR)

    def _return_home(self) -> None:
        """Return the arm to the home position."""
        self._set_state(State.RETURNING_HOME)

        if not self._move_named_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('MoveToNamedPose not available')
            self._reset_to_idle()
            return

        goal = MoveToNamedPose.Goal()
        goal.pose_name = self._home_pose
        goal.velocity_scaling = 0.5

        send_future = self._move_named_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_return_accepted)

    def _on_return_accepted(self, future) -> None:
        """Handle return home goal acceptance.

        Args:
            future: Future with goal handle.
        """
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._reset_to_idle()
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_return_done)

    def _on_return_done(self, future) -> None:
        """Handle return home completion.

        Args:
            future: Future with result.
        """
        self.get_logger().info('Returned to home position')
        self._reset_to_idle()

    def _reset_to_idle(self) -> None:
        """Reset FSM to IDLE state."""
        self._current_product_id = None
        self._current_product_ready = None
        self._assigned_bin = None
        self._set_state(State.IDLE)


def main(args: list = None) -> None:
    """Run the sorting logic node."""
    rclpy.init(args=args)
    node = SortingLogicNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
