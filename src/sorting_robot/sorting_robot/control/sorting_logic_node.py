# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Sorting logic FSM node.

Implements the finite state machine for the sorting workflow:
IDLE -> CLASSIFYING -> PICKING -> PLACING -> RETURNING -> IDLE.

Controls conveyor speed: stops belt during pick/place, restarts after.
"""

from enum import IntEnum
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import Pose
from sorting_robot_msgs.action import MoveToNamedPose, PickPlace
from sorting_robot_msgs.msg import ProductReady, SortingState
from geometry_msgs.msg import Vector3
from sorting_robot_msgs.srv import (
    ClassifyProduct,
    GetProductInfo,
    PlaceInBin,
    RemoveProduct,
    SetConveyorSpeed,
)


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
        self.declare_parameter('bin_a_position', [0.0, 0.3, 0.22])
        self.declare_parameter('bin_b_position', [0.0, -0.3, 0.22])
        self.declare_parameter('bin_a_size', [0.12, 0.12, 0.10])
        self.declare_parameter('bin_b_size', [0.12, 0.12, 0.10])
        self.declare_parameter('bin_a_center', [0.0, 0.25, 0.10])
        self.declare_parameter('bin_b_center', [0.0, -0.25, 0.10])
        self.declare_parameter('default_conveyor_speed', 0.01)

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
        self._bin_positions = {
            'bin_a': self.get_parameter(
                'bin_a_position'
            ).get_parameter_value().double_array_value,
            'bin_b': self.get_parameter(
                'bin_b_position'
            ).get_parameter_value().double_array_value,
        }
        self._bin_sizes = {
            'bin_a': self.get_parameter(
                'bin_a_size'
            ).get_parameter_value().double_array_value,
            'bin_b': self.get_parameter(
                'bin_b_size'
            ).get_parameter_value().double_array_value,
        }
        self._bin_centers = {
            'bin_a': self.get_parameter(
                'bin_a_center'
            ).get_parameter_value().double_array_value,
            'bin_b': self.get_parameter(
                'bin_b_center'
            ).get_parameter_value().double_array_value,
        }
        self._default_conveyor_speed = self.get_parameter(
            'default_conveyor_speed'
        ).get_parameter_value().double_value

        self._state = State.IDLE
        self._classifying_in_progress = False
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
        self._conveyor_speed_client = self.create_client(
            SetConveyorSpeed,
            '/sorting_robot_simulation/set_conveyor_speed',
            callback_group=self._callback_group,
        )
        self._remove_product_client = self.create_client(
            RemoveProduct,
            '/sorting_robot_simulation/remove_product',
            callback_group=self._callback_group,
        )
        self._place_in_bin_client = self.create_client(
            PlaceInBin,
            '/sorting_robot_control/place_object_in_scene',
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

    # ── Conveyor control ──────────────────────────────────────────────

    def _set_conveyor_speed(self, speed: float) -> None:
        """Set conveyor belt speed.

        Args:
            speed: Desired speed in m/s (0.0 to stop).
        """
        if not self._conveyor_speed_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Conveyor speed service not available')
            return

        request = SetConveyorSpeed.Request()
        request.speed = speed
        future = self._conveyor_speed_client.call_async(request)
        future.add_done_callback(self._on_conveyor_speed_set)

    def _on_conveyor_speed_set(self, future) -> None:
        """Handle conveyor speed response.

        Args:
            future: Future with SetConveyorSpeed response.
        """
        try:
            result = future.result()
            self.get_logger().info(
                f'Conveyor speed: {result.actual_speed:.3f} m/s'
            )
        except Exception as e:
            self.get_logger().warn(f'Failed to set conveyor speed: {e}')

    def _stop_conveyor(self) -> None:
        """Stop the conveyor belt."""
        self.get_logger().info('Stopping conveyor for pick/place')
        self._set_conveyor_speed(0.0)

    def _start_conveyor(self) -> None:
        """Restart the conveyor belt at default speed."""
        self.get_logger().info('Restarting conveyor')
        self._set_conveyor_speed(self._default_conveyor_speed)

    # ── Product removal ───────────────────────────────────────────────

    def _remove_product(self, product_id: str) -> None:
        """Remove a product from the simulation after successful pick.

        Args:
            product_id: ID of the product to remove.
        """
        if not self._remove_product_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Remove product service not available')
            return

        request = RemoveProduct.Request()
        request.product_id = product_id
        future = self._remove_product_client.call_async(request)
        future.add_done_callback(self._on_product_removed)

    def _on_product_removed(self, future) -> None:
        """Handle product removal response.

        Args:
            future: Future with RemoveProduct response.
        """
        try:
            result = future.result()
            if result.success:
                self.get_logger().info(f'Product removed: {result.message}')
            else:
                self.get_logger().warn(
                    f'Product removal failed: {result.message}'
                )
        except Exception as e:
            self.get_logger().warn(f'Product removal error: {e}')

    # ── Place in bin ────────────────────────────────────────────────

    def _place_product_in_bin(
        self, product_id: str, bin_id: str,
    ) -> None:
        """Move a product into its assigned bin.

        Args:
            product_id: ID of the product to place.
            bin_id: Target bin identifier.
        """
        if not self._place_in_bin_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('PlaceInBin service not available')
            return

        bin_pos = self._bin_centers.get(bin_id, [0.0, 0.0, 0.10])
        bin_sz = self._bin_sizes.get(bin_id, [0.12, 0.12, 0.10])

        request = PlaceInBin.Request()
        request.product_id = product_id
        request.bin_id = bin_id
        request.bin_pose = Pose()
        request.bin_pose.position.x = bin_pos[0]
        request.bin_pose.position.y = bin_pos[1]
        request.bin_pose.position.z = bin_pos[2]
        request.bin_pose.orientation.w = 1.0
        request.bin_size = Vector3(
            x=bin_sz[0], y=bin_sz[1], z=bin_sz[2],
        )
        # Pass product info so it can be re-created in the bin
        request.product_type = self._current_product_type
        request.product_color = self._current_product_color
        request.product_shape = self._current_product_shape
        request.product_size = self._current_product_size
        future = self._place_in_bin_client.call_async(request)
        future.add_done_callback(self._on_product_placed)

    def _on_product_placed(self, future) -> None:
        """Handle PlaceInBin response.

        Args:
            future: Future with PlaceInBin response.
        """
        try:
            result = future.result()
            if result.success:
                self.get_logger().info(f'Product placed: {result.message}')
            else:
                self.get_logger().warn(
                    f'Place in bin failed: {result.message}'
                )
        except Exception as e:
            self.get_logger().warn(f'Place in bin error: {e}')

    # ── FSM core ──────────────────────────────────────────────────────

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

        Only accepts new products when IDLE and no product is queued.

        Args:
            msg: ProductReady message.
        """
        if self._state == State.IDLE and self._current_product_ready is None:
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
        elif self._state == State.ERROR:
            self._handle_error()

    def _handle_idle(self) -> None:
        """Handle IDLE state: wait for product ready."""
        if self._current_product_ready is not None:
            self._classifying_in_progress = False
            self._stop_conveyor()
            self._set_state(State.CLASSIFYING)

    def _handle_classifying(self) -> None:
        """Handle CLASSIFYING state: classify the product (once)."""
        if self._classifying_in_progress:
            return

        if self._current_product_id is None:
            self._reset_to_idle()
            return

        if not self._classify_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Classify service not available')
            return

        if not self._product_info_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Product info service not available')
            return

        self._classifying_in_progress = True

        info_request = GetProductInfo.Request()
        info_request.product_id = self._current_product_id
        info_future = self._product_info_client.call_async(info_request)
        info_future.add_done_callback(self._on_product_info_received)

    def _handle_error(self) -> None:
        """Handle ERROR state: recover by resetting to IDLE."""
        self.get_logger().warn('Recovering from ERROR state -> IDLE')
        self._reset_to_idle()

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

            # Store product info for use in pick/place goal and bin placement
            self._current_product_size = result.product.size
            self._current_product_shape = result.product.shape
            self._current_product_color = result.product.color
            self._current_product_type = result.product.type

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

        # Remove product marker from conveyor before pick starts
        if self._current_product_id:
            self._remove_product(self._current_product_id)

        if not self._pick_place_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('PickPlace action server not available')
            self._reset_to_idle()
            return

        goal = PickPlace.Goal()
        goal.product_id = self._current_product_id or ''
        goal.pick_pose = self._current_product_ready.pick_pose

        place_pose = Pose()
        bin_pos = self._bin_positions.get(
            self._assigned_bin, [0.0, 0.0, 0.22]
        )
        place_pose.position.x = bin_pos[0]
        place_pose.position.y = bin_pos[1]
        place_pose.position.z = bin_pos[2]
        place_pose.orientation.x = 1.0
        place_pose.orientation.w = 0.0
        goal.place_pose = place_pose
        goal.bin_id = self._assigned_bin
        goal.product_size = getattr(
            self, '_current_product_size', 0.05
        )
        goal.product_shape = getattr(
            self, '_current_product_shape', 'cube'
        )

        self.get_logger().info(
            f'Sending pick_place goal: product={goal.product_id} '
            f'-> {goal.bin_id}'
        )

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
        self.get_logger().info(
            f'PickPlace: {feedback.progress:.0%} - {feedback.phase}'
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

        On success: remove product from simulation, then return home.
        On failure: reset to IDLE (conveyor restarted in _reset_to_idle).

        Args:
            future: Future with result.
        """
        try:
            result = future.result().result
            if result.success:
                self.get_logger().info(
                    f'PickPlace completed in {result.total_time:.1f}s'
                )
                # Place product in its assigned bin (stays visible)
                if self._current_product_id and self._assigned_bin:
                    self._place_product_in_bin(
                        self._current_product_id, self._assigned_bin
                    )
                self._return_home()
            else:
                self.get_logger().error(
                    f'PickPlace failed: {result.message}'
                )
                self._reset_to_idle()
        except Exception as e:
            self.get_logger().error(f'PickPlace result error: {e}')
            self._reset_to_idle()

    def _return_home(self) -> None:
        """Return the arm to the home position."""
        self._set_state(State.RETURNING_HOME)

        if not self._move_named_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('MoveToNamedPose not available')
            self._reset_to_idle()
            return

        goal = MoveToNamedPose.Goal()
        goal.pose_name = self._home_pose
        goal.velocity_scaling = 0.3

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
        """Reset FSM to IDLE state and restart conveyor."""
        self._current_product_id = None
        self._current_product_ready = None
        self._assigned_bin = None
        self._current_product_size = 0.05
        self._current_product_shape = 'cube'
        self._current_product_color = ''
        self._current_product_type = ''
        self._classifying_in_progress = False
        self._start_conveyor()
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
