# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Utility functions for pose manipulation and conversion."""

import math
from typing import Tuple

from geometry_msgs.msg import Point, Pose, Quaternion, Vector3


def pose_from_xyz_rpy(
    x: float,
    y: float,
    z: float,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> Pose:
    """Create a Pose message from position and RPY angles.

    Args:
        x: X position.
        y: Y position.
        z: Z position.
        roll: Roll angle in radians.
        pitch: Pitch angle in radians.
        yaw: Yaw angle in radians.

    Returns:
        Pose message.
    """
    pose = Pose()
    pose.position = Point(x=x, y=y, z=z)
    pose.orientation = quaternion_from_rpy(roll, pitch, yaw)
    return pose


def quaternion_from_rpy(
    roll: float,
    pitch: float,
    yaw: float,
) -> Quaternion:
    """Convert roll-pitch-yaw angles to a quaternion.

    Args:
        roll: Roll angle in radians.
        pitch: Pitch angle in radians.
        yaw: Yaw angle in radians.

    Returns:
        Quaternion message.
    """
    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)

    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy,
    )


def rpy_from_quaternion(q: Quaternion) -> Tuple[float, float, float]:
    """Convert a quaternion to roll-pitch-yaw angles.

    Args:
        q: Quaternion message.

    Returns:
        Tuple of (roll, pitch, yaw) in radians.
    """
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def pose_distance(pose_a: Pose, pose_b: Pose) -> float:
    """Compute the Euclidean distance between two poses (position only).

    Args:
        pose_a: First pose.
        pose_b: Second pose.

    Returns:
        Distance in meters.
    """
    dx = pose_a.position.x - pose_b.position.x
    dy = pose_a.position.y - pose_b.position.y
    dz = pose_a.position.z - pose_b.position.z
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def interpolate_pose(
    pose_a: Pose,
    pose_b: Pose,
    t: float,
) -> Pose:
    """Linearly interpolate between two poses.

    Simple linear interpolation for position and SLERP approximation
    for orientation.

    Args:
        pose_a: Start pose.
        pose_b: End pose.
        t: Interpolation factor (0.0 = pose_a, 1.0 = pose_b).

    Returns:
        Interpolated pose.
    """
    t = max(0.0, min(1.0, t))

    pose = Pose()
    pose.position.x = pose_a.position.x + t * (
        pose_b.position.x - pose_a.position.x
    )
    pose.position.y = pose_a.position.y + t * (
        pose_b.position.y - pose_a.position.y
    )
    pose.position.z = pose_a.position.z + t * (
        pose_b.position.z - pose_a.position.z
    )

    # Simple quaternion interpolation (normalize after lerp)
    pose.orientation.x = pose_a.orientation.x + t * (
        pose_b.orientation.x - pose_a.orientation.x
    )
    pose.orientation.y = pose_a.orientation.y + t * (
        pose_b.orientation.y - pose_a.orientation.y
    )
    pose.orientation.z = pose_a.orientation.z + t * (
        pose_b.orientation.z - pose_a.orientation.z
    )
    pose.orientation.w = pose_a.orientation.w + t * (
        pose_b.orientation.w - pose_a.orientation.w
    )

    # Normalize quaternion
    norm = math.sqrt(
        pose.orientation.x**2
        + pose.orientation.y**2
        + pose.orientation.z**2
        + pose.orientation.w**2
    )
    if norm > 0:
        pose.orientation.x /= norm
        pose.orientation.y /= norm
        pose.orientation.z /= norm
        pose.orientation.w /= norm

    return pose


def apply_offset(pose: Pose, offset: Vector3) -> Pose:
    """Apply a position offset to a pose.

    Args:
        pose: Original pose.
        offset: Position offset to apply.

    Returns:
        New pose with offset applied.
    """
    result = Pose()
    result.position.x = pose.position.x + offset.x
    result.position.y = pose.position.y + offset.y
    result.position.z = pose.position.z + offset.z
    result.orientation = pose.orientation
    return result
