# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Utilities for loading STL mesh files into MoveIt collision objects.

Provides functions to parse binary STL files and convert them into
``shape_msgs/Mesh`` messages, optionally scaling the vertices so that
a single unit-size STL can represent products of any dimension.
"""

import os
import struct
from typing import List, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from shape_msgs.msg import Mesh, MeshTriangle

# Map product shape names to unit STL filenames.
# Each unit mesh has a ~1 m bounding box centered at the origin.
_SHAPE_STL_MAP = {
    'cube': 'unit_box.STL',
    'box': 'unit_box.STL',
    'cylinder': 'unit_cylinder.STL',
    'sphere': 'unit_sphere.STL',
}


def _get_mesh_directory() -> str:
    """Return the absolute path to the mesh directory.

    Returns:
        Path to ``sorting_robot_description/meshes/``.
    """
    return os.path.join(
        get_package_share_directory('sorting_robot_description'),
        'meshes',
    )


def parse_stl(filepath: str) -> Tuple[List[Tuple[float, float, float]],
                                       List[Tuple[int, int, int]]]:
    """Parse a binary STL file into vertices and triangle indices.

    Duplicate vertices are merged so that the resulting vertex list is
    compact and the triangle indices reference shared vertices.

    Args:
        filepath: Absolute path to a binary STL file.

    Returns:
        Tuple of (vertices, triangles) where vertices is a list of
        (x, y, z) tuples and triangles is a list of (i0, i1, i2)
        index tuples.

    Raises:
        FileNotFoundError: If the STL file does not exist.
        ValueError: If the file is too short or corrupt.
    """
    with open(filepath, 'rb') as f:
        data = f.read()

    if len(data) < 84:
        raise ValueError(f'STL file too short: {filepath}')

    num_triangles = struct.unpack_from('<I', data, 80)[0]
    expected = 84 + num_triangles * 50
    if len(data) < expected:
        raise ValueError(
            f'STL file truncated: expected {expected} bytes, got {len(data)}'
        )

    vertex_map: dict = {}
    vertices: list = []
    triangles: list = []

    offset = 84
    for _ in range(num_triangles):
        # Skip normal (12 bytes)
        offset += 12
        tri_indices = []
        for _ in range(3):
            vx, vy, vz = struct.unpack_from('<3f', data, offset)
            offset += 12
            key = (round(vx, 6), round(vy, 6), round(vz, 6))
            if key not in vertex_map:
                vertex_map[key] = len(vertices)
                vertices.append(key)
            tri_indices.append(vertex_map[key])
        triangles.append(tuple(tri_indices))
        # Skip attribute byte count
        offset += 2

    return vertices, triangles


def load_mesh(shape: str, size: float) -> Mesh:
    """Load a unit STL mesh, scale it, and return a ``shape_msgs/Mesh``.

    The unit STL files have a bounding box of approximately 1 m.
    Vertices are multiplied by *size* so the resulting mesh matches
    the desired product dimensions.

    Args:
        shape: Product shape name (``'cube'``, ``'cylinder'``,
            ``'sphere'``).
        size: Desired product size in metres (edge length for cubes,
            diameter/height for cylinders and spheres).

    Returns:
        A ``shape_msgs/Mesh`` message ready for use in a
        ``CollisionObject``.

    Raises:
        ValueError: If the shape name is not recognised.
        FileNotFoundError: If the corresponding STL file is missing.
    """
    stl_name = _SHAPE_STL_MAP.get(shape)
    if stl_name is None:
        raise ValueError(
            f"Unknown shape '{shape}'. "
            f"Available: {list(_SHAPE_STL_MAP.keys())}"
        )

    filepath = os.path.join(_get_mesh_directory(), stl_name)
    vertices, triangles = parse_stl(filepath)

    mesh_msg = Mesh()
    mesh_msg.vertices = [
        Point(x=v[0] * size, y=v[1] * size, z=v[2] * size)
        for v in vertices
    ]
    mesh_msg.triangles = [
        MeshTriangle(vertex_indices=[t[0], t[1], t[2]])
        for t in triangles
    ]
    return mesh_msg


def load_mesh_xyz(
    shape: str,
    sx: float,
    sy: float,
    sz: float,
) -> Mesh:
    """Load a unit STL mesh with independent per-axis scaling.

    Useful when the desired object is not uniformly scaled (e.g. a
    rectangular box).

    Args:
        shape: Product shape name.
        sx: Scale factor along X.
        sy: Scale factor along Y.
        sz: Scale factor along Z.

    Returns:
        A ``shape_msgs/Mesh`` message.
    """
    stl_name = _SHAPE_STL_MAP.get(shape)
    if stl_name is None:
        raise ValueError(
            f"Unknown shape '{shape}'. "
            f"Available: {list(_SHAPE_STL_MAP.keys())}"
        )

    filepath = os.path.join(_get_mesh_directory(), stl_name)
    vertices, triangles = parse_stl(filepath)

    mesh_msg = Mesh()
    mesh_msg.vertices = [
        Point(x=v[0] * sx, y=v[1] * sy, z=v[2] * sz)
        for v in vertices
    ]
    mesh_msg.triangles = [
        MeshTriangle(vertex_indices=[t[0], t[1], t[2]])
        for t in triangles
    ]
    return mesh_msg
