# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Unit tests for kdl_utils module."""

import numpy as np
import pytest

from sorting_robot.control.kdl_utils import (
    clamp_joint_positions,
    compute_jacobian_pseudoinverse,
    compute_manipulability,
    joint_distance,
    twist_to_joint_velocities,
)


class TestJacobianPseudoinverse:
    """Tests for compute_jacobian_pseudoinverse."""

    def test_identity_jacobian(self) -> None:
        """Test pseudoinverse of identity matrix."""
        jac = np.eye(6)
        pinv = compute_jacobian_pseudoinverse(jac, damping=0.0001)
        # Should be close to identity
        np.testing.assert_allclose(pinv, np.eye(6), atol=0.01)

    def test_rectangular_jacobian(self) -> None:
        """Test pseudoinverse of a 6x3 Jacobian."""
        jac = np.random.randn(6, 3)
        pinv = compute_jacobian_pseudoinverse(jac)
        assert pinv.shape == (3, 6)

    def test_damping_prevents_singular(self) -> None:
        """Test that damping handles near-singular Jacobians."""
        # Near-singular: one row is near-zero
        jac = np.eye(6)
        jac[5, 5] = 1e-10
        pinv = compute_jacobian_pseudoinverse(jac, damping=0.01)
        assert np.all(np.isfinite(pinv))


class TestTwistToJointVelocities:
    """Tests for twist_to_joint_velocities."""

    def test_zero_twist(self) -> None:
        """Test that zero twist gives zero joint velocities."""
        jac = np.eye(6)
        twist = np.zeros(6)
        vel = twist_to_joint_velocities(jac, twist)
        np.testing.assert_allclose(vel, np.zeros(6), atol=1e-10)

    def test_identity_mapping(self) -> None:
        """Test identity Jacobian maps twist directly."""
        jac = np.eye(6)
        twist = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        vel = twist_to_joint_velocities(jac, twist, damping=0.0001)
        np.testing.assert_allclose(vel[0], 1.0, atol=0.01)

    def test_velocity_limiting(self) -> None:
        """Test that joint velocity limits are enforced."""
        jac = np.eye(6)
        twist = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 10.0])
        limits = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        vel = twist_to_joint_velocities(jac, twist, damping=0.0001,
                                         joint_velocity_limits=limits)
        assert np.all(np.abs(vel) <= 1.0 + 0.01)


class TestManipulability:
    """Tests for compute_manipulability."""

    def test_identity_manipulability(self) -> None:
        """Test manipulability of identity Jacobian is 1.0."""
        jac = np.eye(6)
        m = compute_manipulability(jac)
        assert m == pytest.approx(1.0)

    def test_singular_manipulability(self) -> None:
        """Test manipulability at singularity is 0.0."""
        jac = np.zeros((6, 6))
        m = compute_manipulability(jac)
        assert m == pytest.approx(0.0)


class TestClampJointPositions:
    """Tests for clamp_joint_positions."""

    def test_within_limits(self) -> None:
        """Test that positions within limits are unchanged."""
        pos = np.array([0.0, 1.0, -1.0])
        lower = np.array([-2.0, -2.0, -2.0])
        upper = np.array([2.0, 2.0, 2.0])
        clamped = clamp_joint_positions(pos, lower, upper)
        np.testing.assert_array_equal(clamped, pos)

    def test_exceeding_limits(self) -> None:
        """Test that positions outside limits are clamped."""
        pos = np.array([5.0, -5.0, 0.0])
        lower = np.array([-1.0, -1.0, -1.0])
        upper = np.array([1.0, 1.0, 1.0])
        clamped = clamp_joint_positions(pos, lower, upper)
        np.testing.assert_array_equal(clamped, [1.0, -1.0, 0.0])


class TestJointDistance:
    """Tests for joint_distance."""

    def test_same_position(self) -> None:
        """Test distance between identical positions is zero."""
        pos = np.array([1.0, 2.0, 3.0])
        assert joint_distance(pos, pos) == pytest.approx(0.0)

    def test_known_distance(self) -> None:
        """Test a known distance computation."""
        a = np.array([0.0, 0.0])
        b = np.array([3.0, 4.0])
        assert joint_distance(a, b) == pytest.approx(5.0)
