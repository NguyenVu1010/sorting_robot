# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Unit tests for pose_utils module."""

import math

import pytest
from geometry_msgs.msg import Pose, Quaternion, Vector3

from sorting_robot.control.pose_utils import (
    apply_offset,
    interpolate_pose,
    pose_distance,
    pose_from_xyz_rpy,
    quaternion_from_rpy,
    rpy_from_quaternion,
)


class TestQuaternionFromRpy:
    """Tests for quaternion_from_rpy."""

    def test_identity(self) -> None:
        """Test zero RPY gives identity quaternion."""
        q = quaternion_from_rpy(0.0, 0.0, 0.0)
        assert q.w == pytest.approx(1.0)
        assert q.x == pytest.approx(0.0)
        assert q.y == pytest.approx(0.0)
        assert q.z == pytest.approx(0.0)

    def test_yaw_90(self) -> None:
        """Test 90-degree yaw rotation."""
        q = quaternion_from_rpy(0.0, 0.0, math.pi / 2.0)
        assert q.z == pytest.approx(math.sin(math.pi / 4.0), abs=1e-6)
        assert q.w == pytest.approx(math.cos(math.pi / 4.0), abs=1e-6)


class TestRpyFromQuaternion:
    """Tests for rpy_from_quaternion."""

    def test_roundtrip(self) -> None:
        """Test RPY -> quaternion -> RPY roundtrip."""
        roll, pitch, yaw = 0.1, 0.2, 0.3
        q = quaternion_from_rpy(roll, pitch, yaw)
        r2, p2, y2 = rpy_from_quaternion(q)
        assert r2 == pytest.approx(roll, abs=1e-6)
        assert p2 == pytest.approx(pitch, abs=1e-6)
        assert y2 == pytest.approx(yaw, abs=1e-6)

    def test_identity_quaternion(self) -> None:
        """Test identity quaternion gives zero RPY."""
        q = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        r, p, y = rpy_from_quaternion(q)
        assert r == pytest.approx(0.0, abs=1e-6)
        assert p == pytest.approx(0.0, abs=1e-6)
        assert y == pytest.approx(0.0, abs=1e-6)


class TestPoseFromXyzRpy:
    """Tests for pose_from_xyz_rpy."""

    def test_basic_pose(self) -> None:
        """Test creating a pose from position and RPY."""
        pose = pose_from_xyz_rpy(1.0, 2.0, 3.0)
        assert pose.position.x == pytest.approx(1.0)
        assert pose.position.y == pytest.approx(2.0)
        assert pose.position.z == pytest.approx(3.0)
        assert pose.orientation.w == pytest.approx(1.0)


class TestPoseDistance:
    """Tests for pose_distance."""

    def test_same_pose(self) -> None:
        """Test distance between identical poses is zero."""
        pose = pose_from_xyz_rpy(1.0, 2.0, 3.0)
        assert pose_distance(pose, pose) == pytest.approx(0.0)

    def test_known_distance(self) -> None:
        """Test a known distance between two poses."""
        a = pose_from_xyz_rpy(0.0, 0.0, 0.0)
        b = pose_from_xyz_rpy(3.0, 4.0, 0.0)
        assert pose_distance(a, b) == pytest.approx(5.0)


class TestInterpolatePose:
    """Tests for interpolate_pose."""

    def test_t_zero(self) -> None:
        """Test interpolation at t=0 returns start pose."""
        a = pose_from_xyz_rpy(0.0, 0.0, 0.0)
        b = pose_from_xyz_rpy(1.0, 1.0, 1.0)
        result = interpolate_pose(a, b, 0.0)
        assert result.position.x == pytest.approx(0.0)

    def test_t_one(self) -> None:
        """Test interpolation at t=1 returns end pose."""
        a = pose_from_xyz_rpy(0.0, 0.0, 0.0)
        b = pose_from_xyz_rpy(1.0, 1.0, 1.0)
        result = interpolate_pose(a, b, 1.0)
        assert result.position.x == pytest.approx(1.0)

    def test_t_half(self) -> None:
        """Test interpolation at t=0.5 returns midpoint."""
        a = pose_from_xyz_rpy(0.0, 0.0, 0.0)
        b = pose_from_xyz_rpy(2.0, 4.0, 6.0)
        result = interpolate_pose(a, b, 0.5)
        assert result.position.x == pytest.approx(1.0)
        assert result.position.y == pytest.approx(2.0)
        assert result.position.z == pytest.approx(3.0)

    def test_clamp_t(self) -> None:
        """Test that t is clamped to [0, 1]."""
        a = pose_from_xyz_rpy(0.0, 0.0, 0.0)
        b = pose_from_xyz_rpy(1.0, 1.0, 1.0)
        result = interpolate_pose(a, b, 2.0)
        assert result.position.x == pytest.approx(1.0)


class TestApplyOffset:
    """Tests for apply_offset."""

    def test_apply_offset(self) -> None:
        """Test applying a position offset."""
        pose = pose_from_xyz_rpy(1.0, 2.0, 3.0)
        offset = Vector3(x=0.1, y=0.2, z=0.3)
        result = apply_offset(pose, offset)
        assert result.position.x == pytest.approx(1.1)
        assert result.position.y == pytest.approx(2.2)
        assert result.position.z == pytest.approx(3.3)
