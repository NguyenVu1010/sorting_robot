# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Unit tests for mesh_utils module."""

import os

import pytest

from sorting_robot.control.mesh_utils import load_mesh, load_mesh_xyz, parse_stl


@pytest.fixture
def mesh_dir() -> str:
    """Return the path to the installed meshes directory."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(
        get_package_share_directory('sorting_robot_description'), 'meshes',
    )


class TestParseStl:
    """Tests for parse_stl function."""

    def test_unit_box(self, mesh_dir: str) -> None:
        """Test parsing unit_box.STL."""
        verts, tris = parse_stl(os.path.join(mesh_dir, 'unit_box.STL'))
        assert len(verts) == 8
        assert len(tris) == 12

    def test_unit_cylinder(self, mesh_dir: str) -> None:
        """Test parsing unit_cylinder.STL."""
        verts, tris = parse_stl(os.path.join(mesh_dir, 'unit_cylinder.STL'))
        assert len(tris) == 144
        assert len(verts) > 0

    def test_unit_sphere(self, mesh_dir: str) -> None:
        """Test parsing unit_sphere.STL."""
        verts, tris = parse_stl(os.path.join(mesh_dir, 'unit_sphere.STL'))
        assert len(tris) == 1224
        assert len(verts) > 0

    def test_missing_file_raises(self) -> None:
        """Test that missing file raises FileNotFoundError."""
        with pytest.raises(FileNotFoundError):
            parse_stl('/nonexistent/path.STL')


class TestLoadMesh:
    """Tests for load_mesh function."""

    def test_cube(self) -> None:
        """Test loading a cube mesh at size 0.03."""
        mesh = load_mesh('cube', 0.03)
        assert len(mesh.vertices) == 8
        assert len(mesh.triangles) == 12
        xs = [v.x for v in mesh.vertices]
        assert max(xs) == pytest.approx(0.015, abs=1e-4)
        assert min(xs) == pytest.approx(-0.015, abs=1e-4)

    def test_cylinder(self) -> None:
        """Test loading a cylinder mesh."""
        mesh = load_mesh('cylinder', 0.05)
        assert len(mesh.triangles) == 144
        zs = [v.z for v in mesh.vertices]
        assert max(zs) == pytest.approx(0.025, abs=1e-4)

    def test_sphere(self) -> None:
        """Test loading a sphere mesh."""
        mesh = load_mesh('sphere', 0.04)
        assert len(mesh.triangles) == 1224

    def test_unknown_shape_raises(self) -> None:
        """Test that unknown shape raises ValueError."""
        with pytest.raises(ValueError, match='Unknown shape'):
            load_mesh('hexagon', 0.1)


class TestLoadMeshXyz:
    """Tests for load_mesh_xyz function."""

    def test_non_uniform_scale(self) -> None:
        """Test non-uniform scaling of a box."""
        mesh = load_mesh_xyz('cube', 0.1, 0.05, 0.02)
        xs = [v.x for v in mesh.vertices]
        zs = [v.z for v in mesh.vertices]
        assert max(xs) == pytest.approx(0.05, abs=1e-4)
        assert max(zs) == pytest.approx(0.01, abs=1e-4)
