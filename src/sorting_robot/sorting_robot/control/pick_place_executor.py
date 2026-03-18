# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Pick and place executor node using suction gripper (MoveIt attach/detach).

Moves the end effector above a product, allows collision, attaches the
object to suction_cup via MoveIt planning scene, then moves to the
target bin and detaches.
"""

import math
import time
import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import Pose
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sorting_robot_msgs.action import MoveToNamedPose, PickPlace

# Arm geometry constants (must match URDF)
_BASE_Z = 0.25       # joint_0 origin z (world_to_link_2)
_SHOULDER_DZ = 0.05  # joint_1 origin z offset from link_2
_SHOULDER_Z = _BASE_Z + _SHOULDER_DZ  # = 0.30
_L1 = 0.200          # link_3 length (shoulder to elbow)
_L2 = 0.150          # link_4 length (elbow to wrist)
_L3 = 0.050          # link_5 + suction_cup length (wrist to TCP)

try:
    from moveit_msgs.msg import (
        AllowedCollisionEntry,
        AllowedCollisionMatrix,
        AttachedCollisionObject,
        CollisionObject,
        PlanningScene,
    )
    from shape_msgs.msg import SolidPrimitive
    HAS_MOVEIT_MSGS = True
except ImportError:
    HAS_MOVEIT_MSGS = False


class PickPlaceExecutor(Node):
    """Node providing PickPlace and MoveToNamedPose action servers.

    Uses pymoveit2 for motion planning and MoveIt planning scene API
    for suction-style attach/detach with collision management.
    """

    def __init__(self, **kwargs) -> None:
        """Initialize the pick/place executor node."""
        super().__init__('pick_place_executor', **kwargs)

        # Declare parameters
        self.declare_parameter('planning_group', 'sorting_arm')
        self.declare_parameter('tip_link', 'suction_cup')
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

        # Direct trajectory publisher (bypasses MoveIt planning)
        self._traj_pub = self.create_publisher(
            JointTrajectory,
            '/joint_trajectory_controller/joint_trajectory',
            10,
        )
        self._all_joint_names = [
            'joint_0', 'joint_1', 'joint_2', 'joint_3',
        ]

        # Planning scene publisher for attach/detach/collision
        if HAS_MOVEIT_MSGS:
            self._scene_pub = self.create_publisher(
                PlanningScene, '/planning_scene', 10,
            )
        else:
            self._scene_pub = None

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

        # Init pymoveit2
        self._init_moveit2()

        # Publish self-collision ACM after a short delay (after move_group is up)
        if HAS_MOVEIT_MSGS:
            self._acm_timer = self.create_timer(
                3.0, self._publish_self_collision_acm,
            )

        self.get_logger().info('Pick/place executor started (suction mode)')

    def _init_moveit2(self) -> None:
        """Initialize pymoveit2 MoveIt2 interface."""
        try:
            from pymoveit2 import MoveIt2

            self._moveit2 = MoveIt2(
                node=self,
                joint_names=[
                    'joint_0', 'joint_1', 'joint_2', 'joint_3',
                ],
                base_link_name='world',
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

    def _publish_self_collision_acm(self) -> None:
        """Publish ACM to disable all self-collision between robot links.

        Called once at startup to ensure the planning scene ACM is set
        correctly, as a fallback if SRDF disable_collisions is not applied.
        """
        if self._scene_pub is None:
            return

        # Cancel timer - only run once
        self._acm_timer.cancel()

        robot_links = [
            'link_2', 'link_3', 'link_4', 'link_5', 'suction_cup',
        ]

        acm = AllowedCollisionMatrix()
        acm.entry_names = robot_links
        for _ in robot_links:
            entry = AllowedCollisionEntry()
            entry.enabled = [True] * len(robot_links)
            acm.entry_values.append(entry)

        scene = PlanningScene()
        scene.allowed_collision_matrix = acm
        scene.is_diff = True
        self._scene_pub.publish(scene)
        self.get_logger().info(
            'Published self-collision ACM (all robot links allowed)'
        )

    # ── Collision management ──────────────────────────────────────────

    def _allow_collision(self, object_id: str) -> None:
        """Allow collision between robot links and a specific object.

        Args:
            object_id: Collision object to allow.
        """
        if self._scene_pub is None:
            return

        scene = PlanningScene()
        scene.is_diff = True

        # Add the object to the ACM with all-allowed
        acm = AllowedCollisionMatrix()
        robot_links = [
            'link_2', 'link_3',
            'link_4', 'link_5', 'suction_cup',
        ]
        all_names = robot_links + [object_id]

        acm.entry_names = all_names
        for name in all_names:
            entry = AllowedCollisionEntry()
            if name == object_id:
                entry.enabled = [True] * len(all_names)
            else:
                entry.enabled = [False] * len(robot_links) + [True]
            acm.entry_values.append(entry)

        scene.allowed_collision_matrix = acm
        self._scene_pub.publish(scene)
        self.get_logger().info(f'Allowed collision with {object_id}')

    def _disallow_collision(self, object_id: str) -> None:
        """Reset collision matrix (re-enable collision checking).

        Args:
            object_id: Object to re-enable collisions for.
        """
        if self._scene_pub is None:
            return

        scene = PlanningScene()
        scene.is_diff = True
        # Publish empty ACM diff to reset
        scene.allowed_collision_matrix = AllowedCollisionMatrix()
        self._scene_pub.publish(scene)
        self.get_logger().info(f'Reset collision for {object_id}')

    def _add_collision_object(
        self, object_id: str, pose: Pose, size: float, shape: str = 'cube',
    ) -> None:
        """Add a collision object to the planning scene.

        Args:
            object_id: Unique identifier.
            pose: Object pose in world frame.
            size: Object size in meters.
            shape: 'cube', 'cylinder', or 'sphere'.
        """
        if self._scene_pub is None:
            return

        co = CollisionObject()
        co.header = Header(frame_id='world')
        co.id = object_id
        co.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        if shape == 'cylinder':
            primitive.type = SolidPrimitive.CYLINDER
            primitive.dimensions = [size, size / 2.0]
        elif shape == 'sphere':
            primitive.type = SolidPrimitive.SPHERE
            primitive.dimensions = [size / 2.0]
        else:
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [size, size, size]

        co.primitives = [primitive]
        co.primitive_poses = [pose]

        scene = PlanningScene()
        scene.world.collision_objects = [co]
        scene.is_diff = True
        self._scene_pub.publish(scene)

    def _attach_object(self, object_id: str, size: float, shape: str) -> None:
        """Attach object to suction cup link via MoveIt planning scene.

        Args:
            object_id: Object to attach.
            size: Object size.
            shape: Object shape.
        """
        if self._scene_pub is None:
            return

        aco = AttachedCollisionObject()
        aco.link_name = self._tip_link
        aco.touch_links = ['link_5', 'suction_cup']

        co = CollisionObject()
        co.header = Header(frame_id=self._tip_link)
        co.id = object_id
        co.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        if shape == 'cylinder':
            primitive.type = SolidPrimitive.CYLINDER
            primitive.dimensions = [size, size / 2.0]
        elif shape == 'sphere':
            primitive.type = SolidPrimitive.SPHERE
            primitive.dimensions = [size / 2.0]
        else:
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [size, size, size]

        # Object center hangs below the suction cup tip.
        # In the suction_cup frame the X-axis points along the arm
        # (downward when picking), so offset +x = size/2.
        attach_pose = Pose()
        attach_pose.position.x = size / 2.0
        attach_pose.orientation.w = 1.0
        co.primitives = [primitive]
        co.primitive_poses = [attach_pose]
        aco.object = co

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        scene.robot_state.is_diff = True
        scene.is_diff = True
        self._scene_pub.publish(scene)
        self.get_logger().info(f'Attached {object_id} to {self._tip_link}')

    def _detach_object(self, object_id: str) -> None:
        """Detach object from suction cup and remove from scene.

        Args:
            object_id: Object to detach.
        """
        if self._scene_pub is None:
            return

        # Detach
        aco = AttachedCollisionObject()
        aco.link_name = self._tip_link
        aco.object.id = object_id
        aco.object.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [aco]
        scene.robot_state.is_diff = True
        scene.is_diff = True
        self._scene_pub.publish(scene)

        # Remove from world
        time.sleep(0.1)
        co = CollisionObject()
        co.id = object_id
        co.operation = CollisionObject.REMOVE
        scene2 = PlanningScene()
        scene2.world.collision_objects = [co]
        scene2.is_diff = True
        self._scene_pub.publish(scene2)

        self.get_logger().info(f'Detached and removed {object_id}')

    # ── IK and motion helpers ─────────────────────────────────────────

    def _compute_ik_suction_down(
        self, tx: float, ty: float, tz: float,
    ) -> list:
        """Compute joint angles for TCP at (tx, ty, tz) with suction down.

        Uses analytical IK for the 4-DOF arm:
        - joint_0: turntable selects the horizontal direction
        - joints 1-3: 3-link planar arm with constraint j1+j2+j3 = -pi/2

        Args:
            tx: Target X in world frame.
            ty: Target Y in world frame.
            tz: Target Z in world frame.

        Returns:
            Joint values [j0, j1, j2, j3].

        Raises:
            ValueError: If position is unreachable.
        """
        # Turntable angle: arm faces [sin(j0), -cos(j0)]
        j0 = math.atan2(tx, -ty)

        # Horizontal distance from shoulder axis
        R = math.sqrt(tx**2 + ty**2)

        # Vertical offset: wrist must be L3 above TCP (suction hangs down)
        V = tz - _SHOULDER_Z + _L3

        # 2-link IK via cosine law
        D = (R**2 + V**2 - _L1**2 - _L2**2) / (2.0 * _L1 * _L2)
        if abs(D) > 1.0:
            raise ValueError(
                f'Position ({tx:.3f}, {ty:.3f}, {tz:.3f}) unreachable'
            )

        # Elbow-down solution
        j2 = -math.acos(max(-1.0, min(1.0, D)))

        j1 = math.atan2(V, R) - math.atan2(
            _L2 * math.sin(j2), _L1 + _L2 * math.cos(j2),
        )

        j3 = -math.pi / 2.0 - j1 - j2

        # Clamp j1 to limits [0, 3.14] with small tolerance
        if j1 < 0.0 and j1 > -0.05:
            j1 = 0.0
            j3 = -math.pi / 2.0 - j1 - j2

        self.get_logger().debug(
            f'IK({tx:.3f},{ty:.3f},{tz:.3f}) -> '
            f'[{j0:.3f},{j1:.3f},{j2:.3f},{j3:.3f}]'
        )
        return [j0, j1, j2, j3]

    def _move_to_joints(
        self, joint_values: list, duration: float = 2.0,
    ) -> None:
        """Execute a move to joint configuration via trajectory controller.

        Sends the trajectory directly to the joint_trajectory_controller,
        bypassing MoveIt planning. Uses the analytically computed IK
        joint values.

        Args:
            joint_values: Target joint values [j0, j1, j2, j3].
            duration: Time to reach target in seconds.
        """
        traj = JointTrajectory()
        traj.joint_names = self._all_joint_names

        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in joint_values]
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration % 1) * 1e9)
        traj.points = [point]

        self.get_logger().info(
            f'Trajectory to: '
            f'[{", ".join(f"{v:.3f}" for v in joint_values)}] '
            f'({duration:.1f}s)'
        )
        self._traj_pub.publish(traj)
        time.sleep(duration + 0.3)

    # ── Action callbacks ──────────────────────────────────────────────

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
        """Execute multi-phase suction pick and place.

        Uses analytical IK to compute joint configurations from the
        actual pick_pose and place_pose. Approaches targets from above
        for reliable suction contact.

        Sequence:
        1. Approach pick from above
        2. Descend to product contact
        3. Attach (suction on)
        4. Retreat upward with product
        5. Approach place from above
        6. Descend into bin
        7. Detach (suction off)
        8. Retreat upward

        Args:
            goal_handle: Action goal handle.

        Returns:
            PickPlace result.
        """
        result = PickPlace.Result()
        start_time = time.time()

        request = goal_handle.request
        product_id = request.product_id
        pick_pose = request.pick_pose
        place_pose = request.place_pose
        product_size = request.product_size if request.product_size > 0 else 0.05
        product_shape = request.product_shape or 'cube'

        self.get_logger().info(
            f'Pick/place {product_id}: '
            f'pick({pick_pose.position.x:.3f},'
            f'{pick_pose.position.y:.3f},'
            f'{pick_pose.position.z:.3f}) -> '
            f'place({place_pose.position.x:.3f},'
            f'{place_pose.position.y:.3f},'
            f'{place_pose.position.z:.3f})'
        )

        try:
            # Compute IK for pick: approach (above) and contact
            px = pick_pose.position.x
            py = pick_pose.position.y
            pz = pick_pose.position.z
            pick_contact = self._compute_ik_suction_down(px, py, pz)
            pick_approach = self._compute_ik_suction_down(
                px, py, pz + self._approach_dist,
            )

            # Compute IK for place: approach (above) and contact
            bx = place_pose.position.x
            by = place_pose.position.y
            bz = place_pose.position.z
            place_contact = self._compute_ik_suction_down(bx, by, bz)
            place_approach = self._compute_ik_suction_down(
                bx, by, bz + self._retreat_dist,
            )

            # === PICK SEQUENCE ===

            # Phase 1: Approach from above
            self._publish_feedback(goal_handle, 'approaching_pick', 0.10)
            self._move_to_joints(pick_approach)

            # Phase 2: Descend to contact product
            self._publish_feedback(goal_handle, 'descending_to_pick', 0.20)
            self._allow_collision(product_id)
            self._move_to_joints(pick_contact)

            # Phase 3: Attach (suction on)
            self._publish_feedback(goal_handle, 'attaching', 0.30)
            self._attach_object(product_id, product_size, product_shape)
            time.sleep(0.3)

            # Phase 4: Retreat upward with product
            self._publish_feedback(goal_handle, 'retreating_pick', 0.40)
            self._move_to_joints(pick_approach)

            # === PLACE SEQUENCE ===

            # Phase 5: Move to above target bin
            self._publish_feedback(goal_handle, 'approaching_place', 0.55)
            self._move_to_joints(place_approach)

            # Phase 6: Descend into bin
            self._publish_feedback(goal_handle, 'descending_to_place', 0.65)
            self._move_to_joints(place_contact)

            # Phase 7: Detach (suction off)
            self._publish_feedback(goal_handle, 'detaching', 0.75)
            self._detach_object(product_id)
            time.sleep(0.2)

            # Phase 8: Retreat upward
            self._publish_feedback(goal_handle, 'retreating_place', 0.85)
            self._move_to_joints(place_approach)
            self._disallow_collision(product_id)

            result.success = True
            result.message = 'Pick and place completed'
            result.total_time = time.time() - start_time
            goal_handle.succeed()

        except Exception as e:
            # Clean up on failure
            try:
                self._detach_object(product_id)
                self._disallow_collision(product_id)
            except Exception:
                pass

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

        self.get_logger().info(f'Moving to named pose: {pose_name}')

        try:
            feedback = MoveToNamedPose.Feedback()
            feedback.progress = 0.5
            feedback.status_message = f'Moving to {pose_name}'
            goal_handle.publish_feedback(feedback)

            self._move_to_named_pose(pose_name, duration=2.5)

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

    def _move_to_named_pose(
        self, pose_name: str, duration: float = 2.5,
    ) -> None:
        """Execute a move to a named joint configuration.

        Args:
            pose_name: Name of the target pose.
            duration: Time to reach target in seconds.
        """
        joint_values = self._get_named_pose_joints(pose_name)
        self.get_logger().info(f'Named pose: {pose_name}')
        self._move_to_joints(joint_values, duration=duration)

    def _publish_feedback(
        self, goal_handle, phase: str, progress: float,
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
        """Get joint values for a named pose.

        Args:
            pose_name: Name of the pose.

        Returns:
            List of joint positions.
        """
        named_poses = {
            'home': [1.5708, 1.5708, 0.0, 0.0],
            'pick_ready': [1.5708, 0.28, -1.22, -0.63],
            'bin_a': [3.14, 0.11, -1.33, -0.35],
            'bin_b': [0.0, 0.11, -1.33, -0.35],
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
