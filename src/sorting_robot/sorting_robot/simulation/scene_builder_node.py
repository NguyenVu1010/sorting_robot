# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Scene builder node for static scene elements.

Publishes static TF frames, MarkerArray visualization, and provides
bin configuration via service.
"""

from typing import Dict, List

import rclpy
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.timer import Timer

from geometry_msgs.msg import Pose, TransformStamped, Vector3
from visualization_msgs.msg import MarkerArray
from tf2_ros import StaticTransformBroadcaster

from sorting_robot_msgs.msg import SortingBin
from sorting_robot_msgs.srv import GetSortingBins
from sorting_robot.simulation.marker_utils import (
    create_bin_markers,
    create_box_marker,
    get_color,
)


class SceneBuilderNode(LifecycleNode):
    """Lifecycle node that builds and publishes the static scene.

    Creates table, bins, and other static elements with TF frames
    and visualization markers.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the scene builder node."""
        super().__init__('scene_builder_node', **kwargs)

        # Declare parameters
        self.declare_parameter('table_frame', 'table_frame')
        self.declare_parameter('table_position', [0.0, 0.0, 0.2])
        self.declare_parameter('table_size', [1.5, 1.0, 0.4])
        self.declare_parameter('publish_rate', 1.0)

        # Bin parameters are declared dynamically in on_configure
        self._bins: List[SortingBin] = []
        self._timer: Timer | None = None

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Configure scene elements, publishers, and services.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if configuration succeeds.
        """
        self.get_logger().info('Configuring scene builder...')

        # Table parameters
        self._table_frame = self.get_parameter(
            'table_frame'
        ).get_parameter_value().string_value
        table_pos = self.get_parameter(
            'table_position'
        ).get_parameter_value().double_array_value
        table_size = self.get_parameter(
            'table_size'
        ).get_parameter_value().double_array_value
        publish_rate = self.get_parameter(
            'publish_rate'
        ).get_parameter_value().double_value

        self._table_position = table_pos
        self._table_size = table_size

        # Parse bin parameters
        self._bins = []
        self._bin_configs: List[Dict] = []

        # Declare and read bin parameters
        for bin_name in ['bin_a', 'bin_b']:
            prefix = f'bins.{bin_name}'
            self.declare_parameter(f'{prefix}.frame', f'{bin_name}_frame')
            self.declare_parameter(f'{prefix}.position', [0.0, 0.0, 0.0])
            self.declare_parameter(f'{prefix}.size', [0.2, 0.2, 0.15])
            self.declare_parameter(f'{prefix}.bin_type', 'default')
            self.declare_parameter(f'{prefix}.color', 'grey')
            self.declare_parameter(f'{prefix}.capacity', 20)

            frame = self.get_parameter(
                f'{prefix}.frame'
            ).get_parameter_value().string_value
            position = self.get_parameter(
                f'{prefix}.position'
            ).get_parameter_value().double_array_value
            size = self.get_parameter(
                f'{prefix}.size'
            ).get_parameter_value().double_array_value
            bin_type = self.get_parameter(
                f'{prefix}.bin_type'
            ).get_parameter_value().string_value
            color = self.get_parameter(
                f'{prefix}.color'
            ).get_parameter_value().string_value
            capacity = self.get_parameter(
                f'{prefix}.capacity'
            ).get_parameter_value().integer_value

            bin_msg = SortingBin()
            bin_msg.bin_id = bin_name
            bin_msg.bin_type = bin_type
            bin_msg.pose = Pose()
            bin_msg.pose.position.x = position[0]
            bin_msg.pose.position.y = position[1]
            bin_msg.pose.position.z = position[2]
            bin_msg.pose.orientation.w = 1.0
            bin_msg.size = Vector3(x=size[0], y=size[1], z=size[2])
            bin_msg.capacity = capacity
            bin_msg.current_count = 0
            self._bins.append(bin_msg)

            self._bin_configs.append({
                'bin_id': bin_name,
                'frame': frame,
                'position': position,
                'size': size,
                'color': color,
            })

        # Publishers
        self._marker_pub = self.create_publisher(
            MarkerArray,
            '/sorting_robot_simulation/scene_markers',
            10,
        )

        # Service
        self._get_bins_srv = self.create_service(
            GetSortingBins,
            '/sorting_robot_simulation/get_sorting_bins',
            self._get_bins_callback,
        )

        # Static TF broadcaster
        self._tf_broadcaster = StaticTransformBroadcaster(self)

        # Timer for periodic marker publishing
        self._timer = self.create_timer(1.0 / publish_rate, self._publish_markers)
        self._timer.cancel()

        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Activate: broadcast TF and start marker publishing.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if activation succeeds.
        """
        self.get_logger().info('Activating scene builder...')

        # Broadcast static transforms
        self._broadcast_static_tf()

        # Start marker timer
        if self._timer is not None:
            self._timer.reset()

        # Publish markers immediately
        self._publish_markers()

        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Deactivate: stop marker publishing.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if deactivation succeeds.
        """
        self.get_logger().info('Deactivating scene builder...')
        if self._timer is not None:
            self._timer.cancel()
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Clean up resources.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if cleanup succeeds.
        """
        self.get_logger().info('Cleaning up scene builder...')
        return TransitionCallbackReturn.SUCCESS

    def _broadcast_static_tf(self) -> None:
        """Broadcast all static scene transforms."""
        transforms = []
        now = self.get_clock().now().to_msg()

        # Table frame
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'world'
        t.child_frame_id = self._table_frame
        t.transform.translation.x = self._table_position[0]
        t.transform.translation.y = self._table_position[1]
        t.transform.translation.z = self._table_position[2]
        t.transform.rotation.w = 1.0
        transforms.append(t)

        # Bin frames
        for config in self._bin_configs:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = 'world'
            t.child_frame_id = config['frame']
            t.transform.translation.x = config['position'][0]
            t.transform.translation.y = config['position'][1]
            t.transform.translation.z = config['position'][2]
            t.transform.rotation.w = 1.0
            transforms.append(t)

        # Pick zone frame (center of conveyor pick zone, in front of robot)
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'world'
        t.child_frame_id = 'pick_zone_frame'
        t.transform.translation.x = 0.28
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.13
        t.transform.rotation.w = 1.0
        transforms.append(t)

        self._tf_broadcaster.sendTransform(transforms)

    def _publish_markers(self) -> None:
        """Publish scene visualization markers."""
        markers = MarkerArray()

        # Table marker
        table_pose = Pose()
        table_pose.position.x = self._table_position[0]
        table_pose.position.y = self._table_position[1]
        table_pose.position.z = self._table_position[2]
        table_pose.orientation.w = 1.0

        table_marker = create_box_marker(
            marker_id=0,
            ns='scene_table',
            pose=table_pose,
            scale=Vector3(
                x=self._table_size[0],
                y=self._table_size[1],
                z=self._table_size[2],
            ),
            color=get_color('brown'),
        )
        markers.markers.append(table_marker)

        # Bin markers
        bin_data = []
        for i, config in enumerate(self._bin_configs):
            pose = Pose()
            pose.position.x = config['position'][0]
            pose.position.y = config['position'][1]
            pose.position.z = config['position'][2]
            pose.orientation.w = 1.0
            size = Vector3(
                x=config['size'][0],
                y=config['size'][1],
                z=config['size'][2],
            )
            bin_data.append((config['bin_id'], pose, size, config['color']))

        bin_markers = create_bin_markers(bin_data)
        markers.markers.extend(bin_markers.markers)

        self._marker_pub.publish(markers)

    def _get_bins_callback(
        self,
        request: GetSortingBins.Request,
        response: GetSortingBins.Response,
    ) -> GetSortingBins.Response:
        """Handle GetSortingBins service request.

        Args:
            request: Service request.
            response: Service response.

        Returns:
            Populated response with bin information.
        """
        response.bins = self._bins
        return response


def main(args: list = None) -> None:
    """Run the scene builder node."""
    rclpy.init(args=args)
    node = SceneBuilderNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
