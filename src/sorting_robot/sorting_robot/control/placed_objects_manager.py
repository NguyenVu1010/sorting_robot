# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Placed objects manager for bin scene objects.

Manages products placed in sorting bins as MoveIt2 planning scene
collision objects.  Each placed product is added to the planning scene
at a computed grid position inside its target bin so successive objects
do not overlap.
"""

import time
from typing import Dict, List

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import Pose, Vector3
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from sorting_robot_msgs.srv import PlaceInBin

try:
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from shape_msgs.msg import SolidPrimitive
    HAS_MOVEIT_MSGS = True
except ImportError:
    HAS_MOVEIT_MSGS = False


class PlacedObjectsManager(Node):
    """Node managing placed products as MoveIt2 scene collision objects.

    Provides a ``PlaceInBin`` service that:
    1. Computes a grid-offset position inside the target bin.
    2. Adds the product as a collision object in the MoveIt2 planning scene.
    3. Publishes an RViz marker so the product is visible.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the placed objects manager."""
        super().__init__('placed_objects_manager', **kwargs)

        self._callback_group = ReentrantCallbackGroup()

        # Track placed objects per bin: bin_id -> list of object ids
        self._bin_objects: Dict[str, List[str]] = {}
        self._placed_count: Dict[str, int] = {}
        self._next_marker_id: int = 5000

        # Planning scene publisher
        if HAS_MOVEIT_MSGS:
            self._scene_pub = self.create_publisher(
                PlanningScene, '/planning_scene', 10,
            )
        else:
            self._scene_pub = None
            self.get_logger().warn(
                'moveit_msgs not available — collision objects disabled'
            )

        # Visual marker publisher
        self._marker_pub = self.create_publisher(
            MarkerArray,
            '/sorting_robot_control/placed_object_markers',
            10,
        )

        # Service
        self._place_srv = self.create_service(
            PlaceInBin,
            '/sorting_robot_control/place_object_in_scene',
            self._place_callback,
            callback_group=self._callback_group,
        )

        # Periodic marker republish (1 Hz) for late-joining RViz
        self._all_markers: List[Marker] = []
        self._marker_timer = self.create_timer(1.0, self._republish_markers)

        self.get_logger().info('Placed objects manager started')

    # ── Grid layout ───────────────────────────────────────────────────

    @staticmethod
    def compute_bin_position(
        bin_pose: Pose,
        bin_size: Vector3,
        product_size: float,
        slot_index: int,
    ) -> Pose:
        """Compute the world-frame pose for a product inside a bin.

        Products are arranged in a grid on the bin floor.  When the
        grid layer is full the next products stack on top.

        Args:
            bin_pose: Bin centre pose in world frame.
            bin_size: Outer bin dimensions.
            product_size: Product bounding size (cube edge / diameter).
            slot_index: Zero-based placement index for this bin.

        Returns:
            Product centre pose in world frame.
        """
        margin = product_size * 0.6
        inner_x = max(bin_size.x - 2 * margin, product_size)
        inner_y = max(bin_size.y - 2 * margin, product_size)

        cols = max(1, int((inner_x + margin) / (product_size + 0.002)))
        rows = max(1, int((inner_y + margin) / (product_size + 0.002)))
        per_layer = cols * rows

        layer = slot_index // per_layer
        idx_in_layer = slot_index % per_layer
        col = idx_in_layer % cols
        row = idx_in_layer // cols

        if cols > 1:
            dx = -inner_x / 2.0 + col * inner_x / (cols - 1)
        else:
            dx = 0.0
        if rows > 1:
            dy = -inner_y / 2.0 + row * inner_y / (rows - 1)
        else:
            dy = 0.0

        bin_bottom_z = bin_pose.position.z - bin_size.z / 2.0
        dz = product_size / 2.0 + layer * product_size

        pose = Pose()
        pose.position.x = bin_pose.position.x + dx
        pose.position.y = bin_pose.position.y + dy
        pose.position.z = bin_bottom_z + dz
        pose.orientation.w = 1.0
        return pose

    # ── Planning scene helpers ────────────────────────────────────────

    def _add_scene_collision_object(
        self,
        object_id: str,
        pose: Pose,
        size: float,
        shape: str,
    ) -> None:
        """Add a collision object to the MoveIt2 planning scene.

        Args:
            object_id: Unique collision object identifier.
            pose: Object pose in world frame.
            size: Object size in metres.
            shape: ``'cube'``, ``'cylinder'``, or ``'sphere'``.
        """
        if self._scene_pub is None:
            return

        co = CollisionObject()
        co.header = Header(frame_id='world')
        co.id = object_id
        co.operation = CollisionObject.ADD

        prim = SolidPrimitive()
        if shape == 'cylinder':
            prim.type = SolidPrimitive.CYLINDER
            prim.dimensions = [float(size), float(size / 2.0)]
        elif shape == 'sphere':
            prim.type = SolidPrimitive.SPHERE
            prim.dimensions = [float(size / 2.0)]
        else:
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [float(size)] * 3

        co.primitives = [prim]
        co.primitive_poses = [pose]

        scene = PlanningScene()
        scene.world.collision_objects = [co]
        scene.is_diff = True
        self._scene_pub.publish(scene)

    # ── Visual marker helpers ─────────────────────────────────────────

    _SHAPE_COLORS = {
        'red': (0.9, 0.1, 0.1),
        'blue': (0.1, 0.1, 0.9),
        'green': (0.1, 0.9, 0.1),
        'yellow': (0.9, 0.9, 0.1),
    }

    def _create_visual_marker(
        self,
        marker_id: int,
        pose: Pose,
        size: float,
        shape: str,
        color: str,
    ) -> Marker:
        """Create a visual marker for a placed product.

        Args:
            marker_id: Unique marker ID.
            pose: Product pose in world frame.
            size: Product size.
            shape: Product shape.
            color: Product colour name.

        Returns:
            RViz Marker message.
        """
        m = Marker()
        m.header = Header(frame_id='world')
        m.ns = 'placed_objects'
        m.id = marker_id
        m.action = Marker.ADD
        m.pose = pose

        r, g, b = self._SHAPE_COLORS.get(color, (0.7, 0.7, 0.7))
        m.color.r = r
        m.color.g = g
        m.color.b = b
        m.color.a = 1.0

        if shape == 'cylinder':
            m.type = Marker.CYLINDER
            m.scale = Vector3(x=size, y=size, z=size)
        elif shape == 'sphere':
            m.type = Marker.SPHERE
            m.scale = Vector3(x=size, y=size, z=size)
        else:
            m.type = Marker.CUBE
            m.scale = Vector3(x=size, y=size, z=size)

        return m

    def _republish_markers(self) -> None:
        """Republish all placed-object markers at 1 Hz."""
        if self._all_markers:
            ma = MarkerArray()
            ma.markers = list(self._all_markers)
            self._marker_pub.publish(ma)

    # ── Service callback ──────────────────────────────────────────────

    def _place_callback(
        self,
        request: PlaceInBin.Request,
        response: PlaceInBin.Response,
    ) -> PlaceInBin.Response:
        """Place a product in a bin as a MoveIt2 scene collision object.

        Args:
            request: Service request.
            response: Service response.

        Returns:
            Populated response with the placed pose.
        """
        bid = request.bin_id
        pid = request.product_id
        size = request.product_size if request.product_size > 0 else 0.05
        shape = request.product_shape or 'cube'
        color = request.product_color or 'white'

        # Compute slot index and position
        slot = self._placed_count.get(bid, 0)
        self._placed_count[bid] = slot + 1

        placed_pose = self.compute_bin_position(
            request.bin_pose, request.bin_size, size, slot,
        )

        # Unique scene object id
        scene_id = f'bin_{bid}_{slot}'

        # Add to MoveIt2 planning scene
        self._add_scene_collision_object(scene_id, placed_pose, size, shape)

        # Add visual marker
        mid = self._next_marker_id
        self._next_marker_id += 1
        marker = self._create_visual_marker(mid, placed_pose, size, shape, color)
        self._all_markers.append(marker)
        ma = MarkerArray()
        ma.markers = [marker]
        self._marker_pub.publish(ma)

        # Track
        self._bin_objects.setdefault(bid, []).append(scene_id)

        response.success = True
        response.message = (
            f'{pid} placed in {bid} as scene object {scene_id} (slot {slot})'
        )
        response.placed_pose = placed_pose
        self.get_logger().info(response.message)
        return response


def main(args: list = None) -> None:
    """Run the placed objects manager node."""
    rclpy.init(args=args)
    node = PlacedObjectsManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
