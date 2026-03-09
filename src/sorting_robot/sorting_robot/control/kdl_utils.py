# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Utility functions for PyKDL-based kinematics computations."""

from typing import Optional

import numpy as np


def compute_jacobian_pseudoinverse(
    jacobian: np.ndarray,
    damping: float = 0.01,
) -> np.ndarray:
    """Compute the damped pseudoinverse of a Jacobian matrix.

    Uses damped least-squares (Levenberg-Marquardt) to handle
    singularities gracefully.

    Args:
        jacobian: 6xN Jacobian matrix.
        damping: Damping factor for singularity robustness.

    Returns:
        Nx6 pseudoinverse matrix.
    """
    jt = jacobian.T
    identity = np.eye(jacobian.shape[0])
    return jt @ np.linalg.inv(jacobian @ jt + damping**2 * identity)


def twist_to_joint_velocities(
    jacobian: np.ndarray,
    twist: np.ndarray,
    damping: float = 0.01,
    joint_velocity_limits: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Convert a Cartesian twist to joint velocities using the Jacobian.

    Args:
        jacobian: 6xN Jacobian matrix.
        twist: 6x1 desired Cartesian twist [vx, vy, vz, wx, wy, wz].
        damping: Damping factor for pseudoinverse.
        joint_velocity_limits: Optional Nx1 array of max joint velocities.

    Returns:
        Nx1 joint velocity vector.
    """
    j_pinv = compute_jacobian_pseudoinverse(jacobian, damping)
    joint_velocities = j_pinv @ twist

    if joint_velocity_limits is not None:
        # Scale down if any joint exceeds its limit
        scale = 1.0
        for i in range(len(joint_velocities)):
            if joint_velocity_limits[i] > 0:
                ratio = abs(joint_velocities[i]) / joint_velocity_limits[i]
                if ratio > scale:
                    scale = ratio
        if scale > 1.0:
            joint_velocities /= scale

    return joint_velocities


def compute_manipulability(jacobian: np.ndarray) -> float:
    """Compute the manipulability index of the current configuration.

    The manipulability index is sqrt(det(J * J^T)), indicating how
    close the arm is to a singularity.

    Args:
        jacobian: 6xN Jacobian matrix.

    Returns:
        Manipulability index (0.0 at singularity).
    """
    jjt = jacobian @ jacobian.T
    det = np.linalg.det(jjt)
    return float(np.sqrt(max(det, 0.0)))


def clamp_joint_positions(
    positions: np.ndarray,
    lower_limits: np.ndarray,
    upper_limits: np.ndarray,
) -> np.ndarray:
    """Clamp joint positions to their limits.

    Args:
        positions: Joint position array.
        lower_limits: Lower joint limits.
        upper_limits: Upper joint limits.

    Returns:
        Clamped joint positions.
    """
    return np.clip(positions, lower_limits, upper_limits)


def joint_distance(
    positions_a: np.ndarray,
    positions_b: np.ndarray,
) -> float:
    """Compute the L2 distance between two joint configurations.

    Args:
        positions_a: First joint configuration.
        positions_b: Second joint configuration.

    Returns:
        Euclidean distance in joint space.
    """
    return float(np.linalg.norm(positions_a - positions_b))
