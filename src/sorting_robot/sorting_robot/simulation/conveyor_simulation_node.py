# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Conveyor belt simulation node.

Publishes conveyor state, TF, and visualization markers. Provides a service
to control conveyor speed.
"""

import rclpy
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.timer import Timer

from geometry_msgs.msg import Pose, TransformStamped
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray
from tf2_ros import StaticTransformBroadcaster

from sorting_robot_msgs.msg import ConveyorState
from sorting_robot_msgs.srv import SetConveyorSpeed
from sorting_robot.simulation.marker_utils import create_conveyor_markers


class ConveyorSimulationNode(LifecycleNode):
    """Lifecycle node simulating a conveyor belt.

    Publishes conveyor state, broadcasts TF frame, and provides
    RViz MarkerArray visualization.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the conveyor simulation node."""
        super().__init__('conveyor_simulation_node', **kwargs)

        # Declare parameters
        self.declare_parameter('conveyor_frame', 'conveyor_frame')
        self.declare_parameter('parent_frame', 'world')
        self.declare_parameter('conveyor_position', [0.5, 0.0, 0.4])
        self.declare_parameter('conveyor_orientation', [0.0, 0.0, 0.0, 1.0])
        self.declare_parameter('belt_length', 1.0)
        self.declare_parameter('belt_width', 0.3)
        self.declare_parameter('belt_height', 0.02)
        self.declare_parameter('base_height', 0.03)
        self.declare_parameter('default_speed', 0.05)
        self.declare_parameter('max_speed', 0.2)
        self.declare_parameter('publish_rate', 30.0)

        self._timer: Timer | None = None
        self._speed: float = 0.0
        self._is_running: bool = False
        self._product_count: int = 0

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Configure the node: create publishers, services, and TF broadcaster.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if configuration succeeds.
        """
        self.get_logger().info('Configuring conveyor simulation...')

        # Read parameters
        self._conveyor_frame = self.get_parameter(
            'conveyor_frame'
        ).get_parameter_value().string_value
        self._parent_frame = self.get_parameter(
            'parent_frame'
        ).get_parameter_value().string_value
        pos = self.get_parameter(
            'conveyor_position'
        ).get_parameter_value().double_array_value
        orient = self.get_parameter(
            'conveyor_orientation'
        ).get_parameter_value().double_array_value
        self._belt_length = self.get_parameter(
            'belt_length'
        ).get_parameter_value().double_value
        self._belt_width = self.get_parameter(
            'belt_width'
        ).get_parameter_value().double_value
        self._belt_height = self.get_parameter(
            'belt_height'
        ).get_parameter_value().double_value
        self._base_height = self.get_parameter(
            'base_height'
        ).get_parameter_value().double_value
        self._default_speed = self.get_parameter(
            'default_speed'
        ).get_parameter_value().double_value
        self._max_speed = self.get_parameter(
            'max_speed'
        ).get_parameter_value().double_value
        publish_rate = self.get_parameter(
            'publish_rate'
        ).get_parameter_value().double_value

        self._speed = self._default_speed

        # Conveyor pose
        self._conveyor_pose = Pose()
        self._conveyor_pose.position.x = pos[0]
        self._conveyor_pose.position.y = pos[1]
        self._conveyor_pose.position.z = pos[2]
        self._conveyor_pose.orientation.x = orient[0]
        self._conveyor_pose.orientation.y = orient[1]
        self._conveyor_pose.orientation.z = orient[2]
        self._conveyor_pose.orientation.w = orient[3]

        # Publishers
        self._state_pub = self.create_publisher(
            ConveyorState,
            '/sorting_robot_simulation/conveyor_state',
            10,
        )
        self._marker_pub = self.create_publisher(
            MarkerArray,
            '/sorting_robot_simulation/conveyor_markers',
            10,
        )

        # Service
        self._set_speed_srv = self.create_service(
            SetConveyorSpeed,
            '/sorting_robot_simulation/set_conveyor_speed',
            self._set_speed_callback,
        )

        # Static TF
        self._tf_broadcaster = StaticTransformBroadcaster(self)
        self._broadcast_conveyor_tf()

        # Timer
        self._timer = self.create_timer(1.0 / publish_rate, self._timer_callback)
        self._timer.cancel()  # Don't start until activated

        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Activate the node: start publishing.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if activation succeeds.
        """
        self.get_logger().info('Activating conveyor simulation...')
        self._is_running = True
        if self._timer is not None:
            self._timer.reset()

        # Pre-build conveyor markers (static geometry, reused each publish)
        self._conveyor_markers = create_conveyor_markers(
            self._belt_length,
            self._belt_width,
            self._belt_height,
            self._conveyor_pose,
            self._parent_frame,
            base_height=self._base_height,
        )
        self._marker_pub.publish(self._conveyor_markers)

        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Deactivate the node: stop publishing.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if deactivation succeeds.
        """
        self.get_logger().info('Deactivating conveyor simulation...')
        self._is_running = False
        if self._timer is not None:
            self._timer.cancel()
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Clean up the node.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if cleanup succeeds.
        """
        self.get_logger().info('Cleaning up conveyor simulation...')
        if self._timer is not None:
            self._timer.cancel()
        self.destroy_publisher(self._state_pub)
        self.destroy_publisher(self._marker_pub)
        return TransitionCallbackReturn.SUCCESS

    def _broadcast_conveyor_tf(self) -> None:
        """Broadcast the static conveyor frame transform."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self._parent_frame
        t.child_frame_id = self._conveyor_frame
        t.transform.translation.x = self._conveyor_pose.position.x
        t.transform.translation.y = self._conveyor_pose.position.y
        t.transform.translation.z = self._conveyor_pose.position.z
        t.transform.rotation = self._conveyor_pose.orientation
        self._tf_broadcaster.sendTransform(t)

    def _timer_callback(self) -> None:
        """Publish conveyor state and periodically republish markers."""
        msg = ConveyorState()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._conveyor_frame
        msg.speed = self._speed
        msg.length = self._belt_length
        msg.width = self._belt_width
        msg.is_running = self._is_running
        msg.product_count = self._product_count
        self._state_pub.publish(msg)

        # Republish conveyor markers at ~1 Hz so late-joining
        # subscribers (e.g. RViz) can see the static geometry.
        self._marker_tick = getattr(self, '_marker_tick', 0) + 1
        publish_rate = self.get_parameter(
            'publish_rate'
        ).get_parameter_value().double_value
        if self._marker_tick >= int(publish_rate):
            self._marker_tick = 0
            if hasattr(self, '_conveyor_markers'):
                self._marker_pub.publish(self._conveyor_markers)

    def _set_speed_callback(
        self,
        request: SetConveyorSpeed.Request,
        response: SetConveyorSpeed.Response,
    ) -> SetConveyorSpeed.Response:
        """Handle SetConveyorSpeed service request.

        Args:
            request: Service request with desired speed.
            response: Service response to populate.

        Returns:
            Populated service response.
        """
        requested_speed = request.speed
        if requested_speed < 0.0:
            response.success = False
            response.message = 'Speed cannot be negative'
            response.actual_speed = self._speed
        elif requested_speed > self._max_speed:
            self._speed = self._max_speed
            response.success = True
            response.message = f'Speed clamped to max: {self._max_speed}'
            response.actual_speed = self._max_speed
        else:
            self._speed = requested_speed
            response.success = True
            response.message = 'Speed set successfully'
            response.actual_speed = self._speed

        self.get_logger().info(f'Conveyor speed set to {self._speed:.3f} m/s')
        return response

    def update_product_count(self, count: int) -> None:
        """Update the number of products on the conveyor.

        Args:
            count: New product count.
        """
        self._product_count = count


def main(args: list = None) -> None:
    """Run the conveyor simulation node."""
    rclpy.init(args=args)
    node = ConveyorSimulationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
