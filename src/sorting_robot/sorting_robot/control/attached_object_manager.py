# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Attached object manager for MoveIt planning scene.

Manages collision objects in the MoveIt planning scene, supporting
attach/detach operations for grasped products.
"""

from typing import List

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from std_msgs.msg import Header

from sorting_robot_msgs.msg import Product

try:
    from moveit_msgs.msg import (
        AttachedCollisionObject,
        CollisionObject,
        PlanningScene,
    )
    from shape_msgs.msg import SolidPrimitive
    HAS_MOVEIT_MSGS = True
except ImportError:
    HAS_MOVEIT_MSGS = False


class AttachedObjectManager(Node):
    """Node managing collision objects in the MoveIt planning scene.

    Handles adding, attaching, detaching, and removing collision objects
    for products being manipulated by the gripper.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the attached object manager."""
        super().__init__('attached_object_manager', **kwargs)

        if not HAS_MOVEIT_MSGS:
            self.get_logger().warn(
                'moveit_msgs not available. '
                'Attached object manager running in no-op mode.'
            )
            self._scene_pub = None
            return

        # Declare parameters
        self.declare_parameter('planning_scene_topic', '/planning_scene')
        self.declare_parameter('attach_link', 'link_5')
        self.declare_parameter(
            'touch_links',
            ['link_5', 'gripper1', 'gripper2'],
        )
        self.declare_parameter('default_object_size', [0.03, 0.03, 0.03])

        # Read parameters
        planning_scene_topic = self.get_parameter(
            'planning_scene_topic'
        ).get_parameter_value().string_value
        self._attach_link = self.get_parameter(
            'attach_link'
        ).get_parameter_value().string_value
        self._touch_links = self.get_parameter(
            'touch_links'
        ).get_parameter_value().string_array_value
        self._default_size = self.get_parameter(
            'default_object_size'
        ).get_parameter_value().double_array_value

        # Planning scene publisher
        self._scene_pub = self.create_publisher(
            PlanningScene,
            planning_scene_topic,
            10,
        )

        self.get_logger().info('Attached object manager started')

    def add_collision_object(
        self,
        object_id: str,
        pose: Pose,
        size: List[float],
        shape: str = 'cube',
        frame_id: str = 'world',
    ) -> None:
        """Add a collision object to the planning scene.

        Args:
            object_id: Unique object identifier.
            pose: Object pose.
            size: Object dimensions [x, y, z] or [radius, height].
            shape: Object shape ('cube', 'cylinder', 'sphere').
            frame_id: Reference frame.
        """
        if self._scene_pub is None:
            return

        co = CollisionObject()
        co.header = Header(frame_id=frame_id)
        co.id = object_id
        co.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        if shape == 'cylinder':
            primitive.type = SolidPrimitive.CYLINDER
            primitive.dimensions = [
                size[1] if len(size) > 1 else size[0],  # height
                size[0] / 2.0,  # radius
            ]
        elif shape == 'sphere':
            primitive.type = SolidPrimitive.SPHERE
            primitive.dimensions = [size[0] / 2.0]  # radius
        else:  # cube/box
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = list(size[:3])

        co.primitives = [primitive]
        co.primitive_poses = [pose]

        scene = PlanningScene()
        scene.world.collision_objects = [co]
        scene.is_diff = True
        self._scene_pub.publish(scene)

        self.get_logger().info(f'Added collision object: {object_id}')

    def attach_object(
        self,
        object_id: str,
        pose: Pose,
        size: List[float],
        shape: str = 'cube',
    ) -> None:
        """Attach an object to the gripper link.

        Args:
            object_id: Object to attach.
            pose: Object pose relative to attach link.
            size: Object dimensions.
            shape: Object shape.
        """
        if self._scene_pub is None:
            return

        aco = AttachedCollisionObject()
        aco.link_name = self._attach_link
        aco.touch_links = list(self._touch_links)

        co = CollisionObject()
        co.header = Header(frame_id=self._attach_link)
        co.id = object_id
        co.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        if shape == 'cylinder':
            primitive.type = SolidPrimitive.CYLINDER
            primitive.dimensions = [
                size[1] if len(size) > 1 else size[0],
                size[0] / 2.0,
            ]
        elif shape == 'sphere':
            primitive.type = SolidPrimitive.SPHERE
            primitive.dimensions = [size[0] / 2.0]
        else:
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = list(size[:3])

        co.primitives = [primitive]
        co.primitive_poses = [pose]
        aco.object = co

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        scene.is_diff = True
        self._scene_pub.publish(scene)

        self.get_logger().info(
            f'Attached object {object_id} to {self._attach_link}'
        )

    def detach_object(self, object_id: str) -> None:
        """Detach an object from the gripper.

        Args:
            object_id: Object to detach.
        """
        if self._scene_pub is None:
            return

        aco = AttachedCollisionObject()
        aco.link_name = self._attach_link
        aco.object.id = object_id
        aco.object.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        scene.is_diff = True
        self._scene_pub.publish(scene)

        self.get_logger().info(f'Detached object: {object_id}')

    def remove_collision_object(self, object_id: str) -> None:
        """Remove a collision object from the planning scene.

        Args:
            object_id: Object to remove.
        """
        if self._scene_pub is None:
            return

        co = CollisionObject()
        co.id = object_id
        co.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.world.collision_objects = [co]
        scene.is_diff = True
        self._scene_pub.publish(scene)

        self.get_logger().info(f'Removed collision object: {object_id}')

    def add_product_as_collision(self, product: Product) -> None:
        """Add a product as a collision object in the planning scene.

        Args:
            product: Product message.
        """
        if self._scene_pub is None:
            return

        size = [product.size] * 3 if product.size > 0 else self._default_size
        self.add_collision_object(
            object_id=product.id,
            pose=product.pose,
            size=size,
            shape=product.shape,
        )


def main(args: list = None) -> None:
    """Run the attached object manager node."""
    rclpy.init(args=args)
    node = AttachedObjectManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
