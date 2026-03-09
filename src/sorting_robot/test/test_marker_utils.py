# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Unit tests for marker_utils module."""

import pytest
from geometry_msgs.msg import Pose, Vector3
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from sorting_robot.simulation.marker_utils import (
    COLORS,
    create_bin_markers,
    create_box_marker,
    create_conveyor_markers,
    create_cylinder_marker,
    create_delete_marker,
    create_product_marker,
    create_sphere_marker,
    create_text_marker,
    get_color,
)


def _make_pose(x: float = 0.0, y: float = 0.0, z: float = 0.0) -> Pose:
    """Create a simple Pose at given position."""
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z
    pose.orientation.w = 1.0
    return pose


class TestGetColor:
    """Tests for get_color function."""

    def test_known_color(self) -> None:
        """Test that known colors return correct RGBA."""
        color = get_color('red')
        assert color.r == pytest.approx(0.9)
        assert color.a == pytest.approx(1.0)

    def test_unknown_color_returns_white(self) -> None:
        """Test that unknown colors fall back to white."""
        color = get_color('nonexistent')
        assert color.r == pytest.approx(1.0)
        assert color.g == pytest.approx(1.0)
        assert color.b == pytest.approx(1.0)


class TestCreateBoxMarker:
    """Tests for create_box_marker function."""

    def test_basic_box(self) -> None:
        """Test creating a basic box marker."""
        pose = _make_pose(1.0, 2.0, 3.0)
        scale = Vector3(x=0.1, y=0.2, z=0.3)
        color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
        marker = create_box_marker(0, 'test', pose, scale, color)
        assert marker.type == Marker.CUBE
        assert marker.action == Marker.ADD
        assert marker.ns == 'test'
        assert marker.id == 0
        assert marker.scale.x == pytest.approx(0.1)

    def test_custom_frame_id(self) -> None:
        """Test box marker with custom frame ID."""
        marker = create_box_marker(
            1, 'ns', _make_pose(), Vector3(x=1.0, y=1.0, z=1.0),
            ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0), frame_id='base_link',
        )
        assert marker.header.frame_id == 'base_link'


class TestCreateCylinderMarker:
    """Tests for create_cylinder_marker function."""

    def test_cylinder_scale(self) -> None:
        """Test that cylinder scale is set from radius and height."""
        marker = create_cylinder_marker(
            0, 'test', _make_pose(), radius=0.05, height=0.1,
            color=ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0),
        )
        assert marker.type == Marker.CYLINDER
        assert marker.scale.x == pytest.approx(0.1)  # diameter
        assert marker.scale.z == pytest.approx(0.1)  # height


class TestCreateSphereMarker:
    """Tests for create_sphere_marker function."""

    def test_sphere_scale(self) -> None:
        """Test that sphere scale is uniform diameter."""
        marker = create_sphere_marker(
            0, 'test', _make_pose(), diameter=0.05,
            color=ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0),
        )
        assert marker.type == Marker.SPHERE
        assert marker.scale.x == pytest.approx(0.05)
        assert marker.scale.y == pytest.approx(0.05)
        assert marker.scale.z == pytest.approx(0.05)


class TestCreateDeleteMarker:
    """Tests for create_delete_marker function."""

    def test_delete_action(self) -> None:
        """Test that delete marker has correct action."""
        marker = create_delete_marker(5, 'products')
        assert marker.action == Marker.DELETE
        assert marker.id == 5
        assert marker.ns == 'products'


class TestCreateConveyorMarkers:
    """Tests for create_conveyor_markers function."""

    def test_creates_belt_and_rails(self) -> None:
        """Test that conveyor markers include belt and rails."""
        markers = create_conveyor_markers(1.0, 0.3, 0.02, _make_pose())
        assert isinstance(markers, MarkerArray)
        assert len(markers.markers) == 3  # belt + 2 rails


class TestCreateProductMarker:
    """Tests for create_product_marker function."""

    def test_cube_product(self) -> None:
        """Test creating a cube product marker."""
        marker = create_product_marker(0, _make_pose(), 'cube', 'red', 0.03)
        assert marker.type == Marker.CUBE

    def test_cylinder_product(self) -> None:
        """Test creating a cylinder product marker."""
        marker = create_product_marker(0, _make_pose(), 'cylinder', 'blue', 0.03)
        assert marker.type == Marker.CYLINDER

    def test_sphere_product(self) -> None:
        """Test creating a sphere product marker."""
        marker = create_product_marker(0, _make_pose(), 'sphere', 'green', 0.03)
        assert marker.type == Marker.SPHERE


class TestCreateBinMarkers:
    """Tests for create_bin_markers function."""

    def test_creates_bin_and_label(self) -> None:
        """Test that each bin gets a box marker and a label."""
        bins = [
            ('bin_a', _make_pose(0.0, 0.5, 0.45),
             Vector3(x=0.2, y=0.2, z=0.15), 'red'),
        ]
        markers = create_bin_markers(bins)
        assert len(markers.markers) == 2  # box + label

    def test_multiple_bins(self) -> None:
        """Test marker creation for multiple bins."""
        bins = [
            ('bin_a', _make_pose(), Vector3(x=0.2, y=0.2, z=0.15), 'red'),
            ('bin_b', _make_pose(), Vector3(x=0.2, y=0.2, z=0.15), 'blue'),
        ]
        markers = create_bin_markers(bins)
        assert len(markers.markers) == 4  # 2 * (box + label)
