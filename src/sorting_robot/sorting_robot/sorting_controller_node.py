# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Sorting controller node — end-to-end pick-and-place with pymoveit2.

Subscribes to product-ready notifications from the spawn node.  For each
product the controller:

1. Pauses the conveyor.
2. Allows collision between the robot and the product via pymoveit2.
3. Moves the TCP above the product.
4. Descends to contact height.
5. Attaches the product to the suction cup via pymoveit2.
6. Retreats upward.
7. Moves the TCP above the target bin.
8. Descends to the computed bin-slot position.
9. Detaches and places the product as a static collision object.
10. Retreats and returns home.
11. Disallows collision and resumes the conveyor.

All motion uses ``pymoveit2.move_to_configuration()``.  Planning scene
management uses the standard MoveIt2 ``/collision_object`` and
``/attached_collision_object`` topics via the pymoveit2 API.
"""

import copy
import json
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import Pose
from std_msgs.msg import String
from std_srvs.srv import SetBool

from moveit_msgs.msg import CollisionObject

from sorting_robot.control.bin_allocator import BinAllocator
from sorting_robot.control.kinematics import ArmKinematics
from sorting_robot.control.mesh_utils import load_mesh

# ── Named joint configurations (match SRDF) ──────────────────────────
NAMED_POSES = {
    'home':       [1.5708, 1.5708, 0.0, 0.0],
    'pick_ready': [1.5708, 0.28, -1.22, -0.63],
    'bin_a':      [3.14, 0.11, -1.33, -0.35],
    'bin_b':      [0.0, 0.11, -1.33, -0.35],
}

# ── Inline classification ─────────────────────────────────────────────
CLASSIFICATION = {
    'red_cube': 'bin_a',
    'blue_cube': 'bin_a',
    'green_cylinder': 'bin_b',
    'yellow_cylinder': 'bin_b',
}


class SortingControllerNode(Node):
    """Single node that classifies, picks, and places products."""

    def __init__(self, **kwargs) -> None:
        super().__init__('sorting_controller_node', **kwargs)

        self._cb_group = ReentrantCallbackGroup()

        # Parameters
        self.declare_parameter('planning_group', 'sorting_arm')
        self.declare_parameter('tip_link', 'suction_cup')
        self.declare_parameter('base_link', 'world')
        self.declare_parameter('joint_names', ['joint_0', 'joint_1', 'joint_2', 'joint_3'])
        self.declare_parameter('approach_height', 0.05)
        self.declare_parameter('velocity_scaling', 0.3)
        self.declare_parameter('acceleration_scaling', 0.3)
        self.declare_parameter('planning_time', 5.0)
        self.declare_parameter('touch_links', ['link_5', 'suction_cup'])
        self.declare_parameter('bin_a_size', [0.12, 0.12, 0.10])
        self.declare_parameter('bin_b_size', [0.12, 0.12, 0.10])
        self.declare_parameter('bin_a_center', [0.0, 0.25, 0.10])
        self.declare_parameter('bin_b_center', [0.0, -0.25, 0.10])

        self._tip_link = self.get_parameter('tip_link').value
        self._approach_h = self.get_parameter('approach_height').value
        self._touch_links = list(self.get_parameter('touch_links').value)
        self._joint_names = list(self.get_parameter('joint_names').value)

        bin_sizes = {
            'bin_a': list(self.get_parameter('bin_a_size').value),
            'bin_b': list(self.get_parameter('bin_b_size').value),
        }
        bin_centers = {
            'bin_a': list(self.get_parameter('bin_a_center').value),
            'bin_b': list(self.get_parameter('bin_b_center').value),
        }

        # Encapsulated helpers
        self._ik = ArmKinematics()
        self._bin_allocator = BinAllocator(bin_centers, bin_sizes)

        # State
        self._busy = False
        self._lock = threading.Lock()

        # Standard MoveIt2 collision object topic (for placing objects)
        self._collision_pub = self.create_publisher(
            CollisionObject, '/collision_object', 10,
        )

        # Notify spawn node when a product is picked
        self._picked_pub = self.create_publisher(
            String, '/sorting_robot/product_picked', 10,
        )

        # Pause/resume client
        self._pause_client = self.create_client(
            SetBool, '/sorting_robot/pause_conveyor',
            callback_group=self._cb_group,
        )

        # Subscribe to product-ready
        self.create_subscription(
            String, '/sorting_robot/product_ready',
            self._on_product_ready, 10,
            callback_group=self._cb_group,
        )

        # Initialize pymoveit2
        self._moveit2 = None
        self._init_moveit2()

        self.get_logger().info('Sorting controller node started')

    # ── pymoveit2 init ────────────────────────────────────────────────

    def _init_moveit2(self) -> None:
        """Initialize the pymoveit2 MoveIt2 interface."""
        try:
            from pymoveit2 import MoveIt2
            self._moveit2 = MoveIt2(
                node=self,
                joint_names=self._joint_names,
                base_link_name=self.get_parameter('base_link').value,
                end_effector_name=self._tip_link,
                group_name=self.get_parameter('planning_group').value,
                callback_group=self._cb_group,
            )
            self._moveit2.max_velocity = self.get_parameter('velocity_scaling').value
            self._moveit2.max_acceleration = self.get_parameter('acceleration_scaling').value
            self._moveit2.planning_time = self.get_parameter('planning_time').value
            self.get_logger().info('pymoveit2 initialized')
        except ImportError:
            self.get_logger().error('pymoveit2 not available')

    # ── Product-ready callback ────────────────────────────────────────

    def _on_product_ready(self, msg: String) -> None:
        """Handle product-ready notification."""
        with self._lock:
            if self._busy:
                return
            self._busy = True

        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Invalid product JSON: {e}')
            with self._lock:
                self._busy = False
            return

        thread = threading.Thread(
            target=self._sort_cycle, args=(data,), daemon=True,
        )
        thread.start()

    # ── Main sort cycle ───────────────────────────────────────────────

    def _sort_cycle(self, data: dict) -> None:
        """Execute a complete pick-classify-place cycle.

        Args:
            data: Product info dict from JSON notification.
        """
        oid = data['object_id']
        product_type = data['product_type']
        shape = data['shape']
        size = data['size']
        px, py, pz = data['x'], data['y'], data['z']

        try:
            self.get_logger().info(f'Sorting {oid} ({product_type})')

            # 1. Pause conveyor
            self._set_conveyor_paused(True)

            # 2. Classify
            target_bin = CLASSIFICATION.get(product_type, 'bin_b')
            self.get_logger().info(f'{oid} -> {target_bin}')

            # 3. Allow collision between robot and product
            self._allow_collision(oid)
            time.sleep(0.2)

            # 4. Move above product
            pick_top_z = pz + size / 2.0
            self._move_tcp(px, py, pick_top_z + self._approach_h)

            # 5. Descend to contact
            self._move_tcp(px, py, pick_top_z)

            # 6. Attach to suction cup
            self._attach_object(oid)
            self._notify_product_picked(oid)
            time.sleep(0.3)

            # 7. Retreat upward
            self._move_tcp(px, py, pick_top_z + self._approach_h)

            # 8. Compute bin placement pose
            place_pose = self._bin_allocator.allocate(target_bin, size)
            place_x = place_pose.position.x
            place_y = place_pose.position.y
            place_z = place_pose.position.z

            # 9. Move above bin
            self._move_tcp(place_x, place_y, place_z + self._approach_h)

            # 10. Descend into bin
            self._move_tcp(place_x, place_y, place_z)

            # 11. Detach and leave as static collision object
            placed_id = self._detach_and_place(oid, place_pose, size, shape)
            time.sleep(0.2)

            # 12. Allow collision with placed object so retreat/home can plan
            self._allow_collision(placed_id)
            time.sleep(0.1)

            # 13. Retreat
            self._move_tcp(place_x, place_y, place_z + self._approach_h)

            # 14. Return home
            self._move_to_config('home')

            # 15. Resume conveyor
            self._set_conveyor_paused(False)

            self.get_logger().info(f'Sorted {oid} into {target_bin}')

        except Exception as e:
            self.get_logger().error(f'Sort cycle failed for {oid}: {e}')
            try:
                self._detach_object(oid)
            except Exception:
                pass
            self._set_conveyor_paused(False)
            try:
                self._move_to_config('home')
            except Exception:
                pass
        finally:
            with self._lock:
                self._busy = False

    # ── Motion ────────────────────────────────────────────────────────

    def _move_tcp(self, x: float, y: float, z: float) -> None:
        """Move the TCP to a world-frame position with suction pointing down.

        Args:
            x: Target X in world frame.
            y: Target Y in world frame.
            z: Target Z in world frame.
        """
        joints = self._ik.compute_ik(x, y, z)
        self._moveit2.move_to_configuration(joint_positions=joints)
        self._moveit2.wait_until_executed()

    def _move_to_config(self, name: str) -> None:
        """Move to a named joint configuration.

        Args:
            name: Named pose key from NAMED_POSES.
        """
        joints = NAMED_POSES.get(name, NAMED_POSES['home'])
        self._moveit2.move_to_configuration(joint_positions=joints)
        self._moveit2.wait_until_executed()

    # ── Planning scene: collision management (pymoveit2 API) ──────────

    def _allow_collision(self, object_id: str) -> None:
        """Allow collision between all robot links and an object.

        Args:
            object_id: Collision object ID in the planning scene.
        """
        future = self._moveit2.allow_collisions(object_id, True)
        if future is not None:
            self._wait_for_future(future)

    def _disallow_collision(self, object_id: str) -> None:
        """Disallow collision between all robot links and an object.

        Args:
            object_id: Collision object ID in the planning scene.
        """
        future = self._moveit2.allow_collisions(object_id, False)
        if future is not None:
            self._wait_for_future(future)

    # ── Planning scene: attach / detach (pymoveit2 API) ───────────────

    def _attach_object(self, object_id: str) -> None:
        """Attach a collision object to the suction cup link.

        Args:
            object_id: Collision object ID already in the planning scene.
        """
        self._moveit2.attach_collision_object(
            id=object_id,
            link_name=self._tip_link,
            touch_links=self._touch_links,
        )
        self.get_logger().info(f'Attached {object_id}')

    def _detach_object(self, object_id: str) -> None:
        """Detach an object from the suction cup (returns to world).

        Args:
            object_id: Attached collision object ID.
        """
        self._moveit2.detach_collision_object(id=object_id)

    def _detach_and_place(
        self, object_id: str, place_pose: Pose, size: float, shape: str,
    ) -> str:
        """Detach from suction cup and re-add as a static collision object.

        Args:
            object_id: Object to detach.
            place_pose: World-frame pose where the object should remain.
            size: Product size.
            shape: Product shape.

        Returns:
            The placed collision object ID.
        """
        self._detach_object(object_id)
        time.sleep(0.1)

        self._moveit2.remove_collision_object(id=object_id)
        time.sleep(0.1)

        placed_id = f'placed_{object_id}'
        co = CollisionObject()
        co.header.frame_id = 'world'
        co.header.stamp = self.get_clock().now().to_msg()
        co.id = placed_id
        co.operation = CollisionObject.ADD
        co.pose = copy.deepcopy(place_pose)

        mesh_pose = Pose()
        mesh_pose.orientation.w = 1.0
        co.meshes = [load_mesh(shape, size)]
        co.mesh_poses = [mesh_pose]

        self._collision_pub.publish(co)
        self.get_logger().info(f'Placed {placed_id} in bin')
        return placed_id

    # ── Spawn node notification ──────────────────────────────────────

    def _notify_product_picked(self, object_id: str) -> None:
        """Notify spawn node to stop tracking a picked product.

        Args:
            object_id: ID of the product that was picked.
        """
        msg = String()
        msg.data = object_id
        self._picked_pub.publish(msg)

    # ── Conveyor pause/resume ─────────────────────────────────────────

    def _set_conveyor_paused(self, paused: bool) -> None:
        """Pause or resume the conveyor via service call.

        Args:
            paused: True to pause, False to resume.
        """
        if not self._pause_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('Pause service not available')
            return
        req = SetBool.Request()
        req.data = paused
        future = self._pause_client.call_async(req)
        self._wait_for_future(future)

    # ── Utility ───────────────────────────────────────────────────────

    def _wait_for_future(self, future, timeout: float = 3.0) -> None:
        """Block until a future completes or times out.

        Args:
            future: ROS2 future to wait on.
            timeout: Maximum wait time in seconds.
        """
        start = time.time()
        while not future.done() and (time.time() - start) < timeout:
            time.sleep(0.05)
        if not future.done():
            self.get_logger().warn('Future timed out')


def main(args: list = None) -> None:
    """Run the sorting controller node."""
    rclpy.init(args=args)
    node = SortingControllerNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
