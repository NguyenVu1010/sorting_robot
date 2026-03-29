# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Spawn objects node — periodically spawns products on the conveyor.

Products are added to the MoveIt planning scene as mesh-based collision
objects via the standard ``/collision_object`` topic and moved along
the conveyor Y-axis using the ``MOVE`` operation.  When a product enters
the pick zone a notification is published on
``/sorting_robot/product_ready`` as a JSON string.
"""

import copy
import json
import random
import uuid
from dataclasses import dataclass, field
from typing import Dict

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from std_msgs.msg import String
from std_srvs.srv import SetBool

from moveit_msgs.msg import CollisionObject

from sorting_robot.control.mesh_utils import load_mesh


# ── Inline product type registry ──────────────────────────────────────
PRODUCT_TYPES = {
    'red_cube':        {'color': 'red',    'shape': 'cube',     'size': 0.05, 'bin': 'bin_a'},
    'blue_cube':       {'color': 'blue',   'shape': 'cube',     'size': 0.05, 'bin': 'bin_a'},
    'green_cylinder':  {'color': 'green',  'shape': 'cylinder', 'size': 0.05, 'bin': 'bin_b'},
    'yellow_cylinder': {'color': 'yellow', 'shape': 'cylinder', 'size': 0.05, 'bin': 'bin_b'},
}


@dataclass
class ProductInfo:
    """Runtime state of a product on the conveyor."""

    object_id: str
    product_type: str
    shape: str
    color: str
    size: float
    pose: Pose = field(default_factory=Pose)
    announced: bool = False
    cached_mesh: object = None  # shape_msgs/Mesh, loaded once on spawn
    added_to_scene: bool = False  # True after first ADD published


class SpawnObjectsNode(Node):
    """Spawns products on the conveyor as MoveIt collision objects."""

    def __init__(self, **kwargs) -> None:
        super().__init__('spawn_objects_node', **kwargs)

        # Parameters
        self.declare_parameter('conveyor_x', 0.28)
        self.declare_parameter('conveyor_z', 0.10)
        self.declare_parameter('belt_height', 0.02)
        self.declare_parameter('spawn_y', -0.25)
        self.declare_parameter('fall_off_y', 0.25)
        self.declare_parameter('pick_zone_y_min', -0.05)
        self.declare_parameter('pick_zone_y_max', 0.05)
        self.declare_parameter('conveyor_speed', 0.01)
        self.declare_parameter('spawn_interval', 10.0)
        self.declare_parameter('max_products', 1)
        self.declare_parameter('update_rate', 10.0)
        self.declare_parameter(
            'available_types',
            ['red_cube', 'blue_cube', 'green_cylinder', 'yellow_cylinder'],
        )

        self._cx = self.get_parameter('conveyor_x').value
        self._cz = self.get_parameter('conveyor_z').value
        self._belt_h = self.get_parameter('belt_height').value
        self._spawn_y = self.get_parameter('spawn_y').value
        self._fall_y = self.get_parameter('fall_off_y').value
        self._pz_min = self.get_parameter('pick_zone_y_min').value
        self._pz_max = self.get_parameter('pick_zone_y_max').value
        self._speed = self.get_parameter('conveyor_speed').value
        self._spawn_interval = self.get_parameter('spawn_interval').value
        self._max_products = self.get_parameter('max_products').value
        self._update_rate = self.get_parameter('update_rate').value
        self._available_types = self.get_parameter('available_types').value
        self._is_running = True

        self._products: Dict[str, ProductInfo] = {}

        # Standard MoveIt2 collision object topic
        self._collision_pub = self.create_publisher(
            CollisionObject, '/collision_object', 10,
        )
        self._ready_pub = self.create_publisher(
            String, '/sorting_robot/product_ready', 10,
        )

        # Subscribe to product-picked notifications from the controller
        self.create_subscription(
            String, '/sorting_robot/product_picked',
            self._on_product_picked, 10,
        )

        # Pause/resume service
        self.create_service(SetBool, '/sorting_robot/pause_conveyor', self._pause_cb)

        # Timers
        self.create_timer(1.0 / self._update_rate, self._update)
        self.create_timer(self._spawn_interval, self._auto_spawn)

        self.get_logger().info('Spawn objects node started')

    # ── Spawning ──────────────────────────────────────────────────────

    def _auto_spawn(self) -> None:
        """Spawn a random product if conveyor is not full."""
        if not self._is_running:
            return
        if len(self._products) >= self._max_products:
            return

        if not self._available_types:
            return

        type_name = random.choice(self._available_types)
        info = PRODUCT_TYPES.get(type_name)
        if info is None:
            return

        oid = f'product_{uuid.uuid4().hex[:8]}'
        surface_z = self._cz + self._belt_h / 2.0 + info['size'] / 2.0

        pose = Pose()
        pose.position.x = self._cx
        pose.position.y = self._spawn_y
        pose.position.z = surface_z
        pose.orientation.w = 1.0

        product = ProductInfo(
            object_id=oid,
            product_type=type_name,
            shape=info['shape'],
            color=info['color'],
            size=info['size'],
            pose=pose,
            cached_mesh=load_mesh(info['shape'], info['size']),
        )
        self._products[oid] = product

        # ADD collision object to planning scene
        self._add_collision_object(product)
        self.get_logger().info(f'Spawned {oid} ({type_name})')

    # ── Update loop ───────────────────────────────────────────────────

    def _update(self) -> None:
        """Move products along Y-axis, detect pick zone, remove fallen."""
        if not self._is_running:
            return

        dt = 1.0 / self._update_rate
        to_remove = []

        for oid, p in self._products.items():
            p.pose.position.y += self._speed * dt

            # Fell off?
            if p.pose.position.y > self._fall_y:
                to_remove.append(oid)
                continue

            # MOVE collision object to new pose
            self._move_collision_object(p)

            # Pick zone?
            if (self._pz_min <= p.pose.position.y <= self._pz_max
                    and not p.announced):
                p.announced = True
                self._publish_ready(p)

        for oid in to_remove:
            self._remove_collision_object(oid)
            del self._products[oid]
            self.get_logger().info(f'{oid} fell off conveyor')

    # ── Collision object helpers (standard MoveIt2 topic API) ─────────

    def _add_collision_object(self, p: ProductInfo) -> None:
        """Publish a CollisionObject ADD to ``/collision_object``.

        Uses the standard MoveIt2 monitored topic so objects appear in
        the planning scene monitor and the RViz Scene Objects tab.

        Args:
            p: Product info with cached mesh.
        """
        co = CollisionObject()
        co.header.frame_id = 'world'
        co.header.stamp = self.get_clock().now().to_msg()
        co.id = p.object_id
        co.operation = CollisionObject.ADD

        # Object pose in world frame
        co.pose = copy.deepcopy(p.pose)

        # Mesh at object origin (mesh_poses are relative to co.pose)
        mesh_pose = Pose()
        mesh_pose.orientation.w = 1.0
        co.meshes = [p.cached_mesh]
        co.mesh_poses = [mesh_pose]

        self._collision_pub.publish(co)
        p.added_to_scene = True

    def _move_collision_object(self, p: ProductInfo) -> None:
        """Publish a CollisionObject MOVE to update the object pose.

        Only sends the new pose — no mesh data required.

        Args:
            p: Product info with updated pose.
        """
        co = CollisionObject()
        co.header.frame_id = 'world'
        co.header.stamp = self.get_clock().now().to_msg()
        co.id = p.object_id
        co.operation = CollisionObject.MOVE
        co.pose = copy.deepcopy(p.pose)
        self._collision_pub.publish(co)

    def _remove_collision_object(self, object_id: str) -> None:
        """Publish a CollisionObject REMOVE to delete the object.

        Args:
            object_id: ID of the collision object to remove.
        """
        co = CollisionObject()
        co.header.stamp = self.get_clock().now().to_msg()
        co.id = object_id
        co.operation = CollisionObject.REMOVE
        self._collision_pub.publish(co)

    # ── Notifications ─────────────────────────────────────────────────

    def _publish_ready(self, p: ProductInfo) -> None:
        """Publish product-ready JSON notification."""
        msg = String()
        msg.data = json.dumps({
            'object_id': p.object_id,
            'product_type': p.product_type,
            'shape': p.shape,
            'color': p.color,
            'size': p.size,
            'x': p.pose.position.x,
            'y': p.pose.position.y,
            'z': p.pose.position.z,
        })
        self._ready_pub.publish(msg)
        self.get_logger().info(f'{p.object_id} in pick zone')

    # ── Product picked callback ────────────────────────────────────────

    def _on_product_picked(self, msg: String) -> None:
        """Remove a product from tracking after the controller picks it.

        Args:
            msg: String message containing the object_id.
        """
        oid = msg.data
        if oid in self._products:
            del self._products[oid]
            self.get_logger().info(f'{oid} picked by controller, removed from tracking')

    # ── Service callbacks ─────────────────────────────────────────────

    def _pause_cb(
        self, request: SetBool.Request, response: SetBool.Response,
    ) -> SetBool.Response:
        """Pause or resume the conveyor.

        Args:
            request: True = pause, False = resume.
            response: Service response.

        Returns:
            Populated response.
        """
        self._is_running = not request.data
        state = 'paused' if request.data else 'running'
        response.success = True
        response.message = f'Conveyor {state}'
        self.get_logger().info(f'Conveyor {state}')
        return response


def main(args: list = None) -> None:
    """Run the spawn objects node."""
    rclpy.init(args=args)
    node = SpawnObjectsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
