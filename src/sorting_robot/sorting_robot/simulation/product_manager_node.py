# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Product manager node for spawning and tracking products.

Manages product lifecycle on the conveyor belt: spawning, movement
along Y-axis, pick zone detection, and removal.
"""

import random
import uuid
from typing import Dict

import rclpy
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.timer import Timer

from geometry_msgs.msg import Pose, TransformStamped
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray
from tf2_ros import TransformBroadcaster

from sorting_robot_msgs.msg import (
    ConveyorState,
    Product,
    ProductArray,
    ProductReady,
)
from sorting_robot_msgs.srv import GetProductInfo, RemoveProduct, SpawnProduct
from sorting_robot.simulation.marker_utils import (
    create_delete_marker,
    create_product_markers,
)
from sorting_robot.simulation.product_types import ProductTypeRegistry


class ProductManagerNode(LifecycleNode):
    """Lifecycle node managing products on the conveyor.

    Handles spawning, movement simulation along Y-axis, pick zone
    detection, and product removal.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the product manager node."""
        super().__init__('product_manager_node', **kwargs)

        # Declare parameters
        self.declare_parameter('spawn_interval', 4.0)
        self.declare_parameter('auto_spawn', True)
        self.declare_parameter('max_products_on_conveyor', 3)
        self.declare_parameter('conveyor_x', 0.3)
        self.declare_parameter('spawn_y', -0.5)
        self.declare_parameter('fall_off_y', 0.5)
        self.declare_parameter('pick_zone_y_min', -0.05)
        self.declare_parameter('pick_zone_y_max', 0.05)
        self.declare_parameter('pick_zone_tolerance', 0.05)
        self.declare_parameter('belt_height', 0.02)
        self.declare_parameter(
            'available_types',
            ['red_cube', 'blue_cube', 'green_cylinder', 'yellow_cylinder'],
        )
        self.declare_parameter('conveyor_z', 0.10)
        self.declare_parameter('publish_rate', 30.0)

        self._products: Dict[str, Product] = {}
        self._marker_ids: Dict[str, int] = {}
        self._next_marker_id: int = 0
        self._announced_products: set = set()
        self._conveyor_speed: float = 0.0
        self._registry = ProductTypeRegistry()
        self._timer: Timer | None = None
        self._spawn_timer: Timer | None = None

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Configure publishers, subscribers, services, and timers.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if configuration succeeds.
        """
        self.get_logger().info('Configuring product manager...')

        # Read parameters
        self._spawn_interval = self.get_parameter(
            'spawn_interval'
        ).get_parameter_value().double_value
        self._auto_spawn = self.get_parameter(
            'auto_spawn'
        ).get_parameter_value().bool_value
        self._max_products = self.get_parameter(
            'max_products_on_conveyor'
        ).get_parameter_value().integer_value
        self._conveyor_x = self.get_parameter(
            'conveyor_x'
        ).get_parameter_value().double_value
        self._spawn_y = self.get_parameter(
            'spawn_y'
        ).get_parameter_value().double_value
        self._fall_off_y = self.get_parameter(
            'fall_off_y'
        ).get_parameter_value().double_value
        self._pick_zone_y_min = self.get_parameter(
            'pick_zone_y_min'
        ).get_parameter_value().double_value
        self._pick_zone_y_max = self.get_parameter(
            'pick_zone_y_max'
        ).get_parameter_value().double_value
        self._pick_zone_tolerance = self.get_parameter(
            'pick_zone_tolerance'
        ).get_parameter_value().double_value
        self._belt_height = self.get_parameter(
            'belt_height'
        ).get_parameter_value().double_value
        self._conveyor_z = self.get_parameter(
            'conveyor_z'
        ).get_parameter_value().double_value
        self._available_types = self.get_parameter(
            'available_types'
        ).get_parameter_value().string_array_value
        publish_rate = self.get_parameter(
            'publish_rate'
        ).get_parameter_value().double_value

        # Publishers
        self._product_array_pub = self.create_publisher(
            ProductArray,
            '/sorting_robot_simulation/products',
            10,
        )
        self._product_ready_pub = self.create_publisher(
            ProductReady,
            '/sorting_robot_simulation/product_ready',
            10,
        )
        self._marker_pub = self.create_publisher(
            MarkerArray,
            '/sorting_robot_simulation/product_markers',
            10,
        )

        # Subscriber
        self._conveyor_sub = self.create_subscription(
            ConveyorState,
            '/sorting_robot_simulation/conveyor_state',
            self._conveyor_state_callback,
            10,
        )

        # Services
        self._spawn_srv = self.create_service(
            SpawnProduct,
            '/sorting_robot_simulation/spawn_product',
            self._spawn_callback,
        )
        self._remove_srv = self.create_service(
            RemoveProduct,
            '/sorting_robot_simulation/remove_product',
            self._remove_callback,
        )
        self._get_info_srv = self.create_service(
            GetProductInfo,
            '/sorting_robot_simulation/get_product_info',
            self._get_info_callback,
        )

        # TF
        self._tf_broadcaster = TransformBroadcaster(self)

        # Timers
        self._timer = self.create_timer(1.0 / publish_rate, self._update_callback)
        self._timer.cancel()

        if self._auto_spawn:
            self._spawn_timer = self.create_timer(
                self._spawn_interval, self._auto_spawn_callback
            )
            self._spawn_timer.cancel()

        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Activate: start timers.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if activation succeeds.
        """
        self.get_logger().info('Activating product manager...')
        if self._timer is not None:
            self._timer.reset()
        if self._auto_spawn and self._spawn_timer is not None:
            self._spawn_timer.reset()
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Deactivate: stop timers.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if deactivation succeeds.
        """
        self.get_logger().info('Deactivating product manager...')
        if self._timer is not None:
            self._timer.cancel()
        if self._spawn_timer is not None:
            self._spawn_timer.cancel()
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Clean up resources.

        Args:
            state: Current lifecycle state.

        Returns:
            SUCCESS if cleanup succeeds.
        """
        self.get_logger().info('Cleaning up product manager...')
        self._products.clear()
        self._marker_ids.clear()
        return TransitionCallbackReturn.SUCCESS

    def _conveyor_state_callback(self, msg: ConveyorState) -> None:
        """Update conveyor speed from state message.

        Args:
            msg: Conveyor state message.
        """
        self._conveyor_speed = msg.speed if msg.is_running else 0.0

    def _spawn_product(
        self,
        product_type: str,
        color: str,
        shape: str,
        size: float,
    ) -> str:
        """Spawn a new product at the start of the conveyor belt.

        Args:
            product_type: Product type name.
            color: Product color.
            shape: Product shape.
            size: Product size in meters.

        Returns:
            Product ID string.
        """
        product_id = f'product_{uuid.uuid4().hex[:8]}'

        product = Product()
        product.id = product_id
        product.type = product_type
        product.color = color
        product.shape = shape
        product.size = size
        product.is_on_conveyor = True
        product.is_picked = False
        product.assigned_bin = ''

        # Spawn at start of conveyor (Y = spawn_y, X = conveyor_x)
        # Product center Z = belt top surface + half product size
        belt_surface_z = self._conveyor_z + self._belt_height / 2.0
        product.pose = Pose()
        product.pose.position.x = self._conveyor_x
        product.pose.position.y = self._spawn_y
        product.pose.position.z = belt_surface_z + size / 2.0
        product.pose.orientation.w = 1.0

        self._products[product_id] = product
        self._marker_ids[product_id] = self._next_marker_id
        self._next_marker_id += 1

        self.get_logger().info(
            f'Spawned product {product_id} ({product_type})'
        )
        return product_id

    def _update_callback(self) -> None:
        """Update product positions along Y-axis and publish state."""
        now = self.get_clock().now()
        publish_rate = self.get_parameter(
            'publish_rate'
        ).get_parameter_value().double_value
        dt = 1.0 / publish_rate

        markers = MarkerArray()
        products_to_remove = []
        stamp = now.to_msg()

        for pid, product in self._products.items():
            if product.is_on_conveyor and not product.is_picked:
                # Move product along conveyor (Y-axis)
                product.pose.position.y += self._conveyor_speed * dt

                # Check if product fell off conveyor end
                if product.pose.position.y > self._fall_off_y:
                    products_to_remove.append(pid)
                    markers.markers.append(
                        create_delete_marker(self._marker_ids[pid], 'products')
                    )
                    markers.markers.append(
                        create_delete_marker(
                            self._marker_ids[pid] + 1000, 'product_labels'
                        )
                    )
                    continue

                # Check if in pick zone (along Y-axis) - announce once
                if (
                    self._pick_zone_y_min
                    <= product.pose.position.y
                    <= self._pick_zone_y_max
                    and pid not in self._announced_products
                ):
                    self._announced_products.add(pid)
                    self._publish_product_ready(product)

            # Broadcast product TF
            t = TransformStamped()
            t.header.stamp = now.to_msg()
            t.header.frame_id = 'world'
            t.child_frame_id = f'{pid}_frame'
            t.transform.translation.x = product.pose.position.x
            t.transform.translation.y = product.pose.position.y
            t.transform.translation.z = product.pose.position.z
            t.transform.rotation = product.pose.orientation
            self._tf_broadcaster.sendTransform(t)

            # Create product markers (shape + label)
            product_markers = create_product_markers(
                marker_id=self._marker_ids[pid],
                pose=product.pose,
                shape=product.shape,
                color_name=product.color,
                size=product.size,
                product_type=product.type,
            )
            for m in product_markers:
                m.header.stamp = stamp
            markers.markers.extend(product_markers)

        # Remove products that fell off
        for pid in products_to_remove:
            del self._products[pid]
            del self._marker_ids[pid]
            self._announced_products.discard(pid)
            self.get_logger().info(f'Product {pid} fell off conveyor')

        # Publish
        if markers.markers:
            self._marker_pub.publish(markers)

        product_array = ProductArray()
        product_array.products = list(self._products.values())
        self._product_array_pub.publish(product_array)

    def _publish_product_ready(self, product: Product) -> None:
        """Publish a ProductReady message for a product in the pick zone.

        Args:
            product: Product that is ready for picking.
        """
        msg = ProductReady()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.product = product
        # Pick pose targets the top surface of the product so the suction
        # cup makes contact there, not at the product center.
        msg.pick_pose = Pose()
        msg.pick_pose.position.x = product.pose.position.x
        msg.pick_pose.position.y = product.pose.position.y
        msg.pick_pose.position.z = (
            product.pose.position.z + product.size / 2.0
        )
        msg.pick_pose.orientation.x = 1.0  # Point down
        msg.pick_pose.orientation.y = 0.0
        msg.pick_pose.orientation.z = 0.0
        msg.pick_pose.orientation.w = 0.0
        # Estimate time remaining based on speed
        if self._conveyor_speed > 0:
            remaining_dist = self._pick_zone_y_max - product.pose.position.y
            msg.time_remaining = remaining_dist / self._conveyor_speed
        else:
            msg.time_remaining = float('inf')
        self._product_ready_pub.publish(msg)

    def _auto_spawn_callback(self) -> None:
        """Automatically spawn products at configured interval."""
        conveyor_count = sum(
            1 for p in self._products.values() if p.is_on_conveyor
        )
        if conveyor_count >= self._max_products:
            return

        if not self._available_types:
            return

        type_name = random.choice(self._available_types)
        type_info = self._registry.get_product_type(type_name)
        if type_info:
            self._spawn_product(
                type_info.type_name,
                type_info.color,
                type_info.shape,
                type_info.default_size,
            )

    def _spawn_callback(
        self,
        request: SpawnProduct.Request,
        response: SpawnProduct.Response,
    ) -> SpawnProduct.Response:
        """Handle SpawnProduct service request.

        Args:
            request: Service request.
            response: Service response.

        Returns:
            Populated response.
        """
        conveyor_count = sum(
            1 for p in self._products.values() if p.is_on_conveyor
        )
        if conveyor_count >= self._max_products:
            response.success = False
            response.message = 'Conveyor is full'
            response.product_id = ''
            return response

        product_type = request.product_type or 'unknown'
        color = request.color or 'white'
        shape = request.shape or 'cube'
        size = request.size if request.size > 0 else 0.03

        product_id = self._spawn_product(product_type, color, shape, size)
        response.success = True
        response.message = f'Product {product_id} spawned'
        response.product_id = product_id
        return response

    def _remove_callback(
        self,
        request: RemoveProduct.Request,
        response: RemoveProduct.Response,
    ) -> RemoveProduct.Response:
        """Handle RemoveProduct service request.

        Args:
            request: Service request.
            response: Service response.

        Returns:
            Populated response.
        """
        pid = request.product_id
        if pid not in self._products:
            response.success = False
            response.message = f'Product {pid} not found'
            return response

        # Publish delete marker
        if pid in self._marker_ids:
            markers = MarkerArray()
            markers.markers.append(
                create_delete_marker(self._marker_ids[pid], 'products')
            )
            markers.markers.append(
                create_delete_marker(self._marker_ids[pid] + 1000, 'product_labels')
            )
            self._marker_pub.publish(markers)
            del self._marker_ids[pid]

        del self._products[pid]
        self._announced_products.discard(pid)
        response.success = True
        response.message = f'Product {pid} removed'
        return response

    def _get_info_callback(
        self,
        request: GetProductInfo.Request,
        response: GetProductInfo.Response,
    ) -> GetProductInfo.Response:
        """Handle GetProductInfo service request.

        Args:
            request: Service request.
            response: Service response.

        Returns:
            Populated response.
        """
        pid = request.product_id
        if pid not in self._products:
            response.success = False
            response.message = f'Product {pid} not found'
            return response

        response.success = True
        response.message = 'OK'
        response.product = self._products[pid]
        return response



def main(args: list = None) -> None:
    """Run the product manager node."""
    rclpy.init(args=args)
    node = ProductManagerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
