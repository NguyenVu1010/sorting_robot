# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Utility functions for creating RViz visualization markers."""

import math
from typing import List, Tuple

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, Quaternion, Vector3
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray


# Color presets
COLORS = {
    'red': ColorRGBA(r=0.9, g=0.1, b=0.1, a=1.0),
    'green': ColorRGBA(r=0.1, g=0.9, b=0.1, a=1.0),
    'blue': ColorRGBA(r=0.1, g=0.1, b=0.9, a=1.0),
    'yellow': ColorRGBA(r=0.9, g=0.9, b=0.1, a=1.0),
    'orange': ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0),
    'white': ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0),
    'grey': ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.8),
    'dark_grey': ColorRGBA(r=0.3, g=0.3, b=0.3, a=1.0),
    'brown': ColorRGBA(r=0.6, g=0.3, b=0.1, a=1.0),
    'silver': ColorRGBA(r=0.75, g=0.75, b=0.75, a=1.0),
}


def get_color(name: str) -> ColorRGBA:
    """Get a ColorRGBA by name, defaulting to white if not found.

    Args:
        name: Color name string.

    Returns:
        ColorRGBA message.
    """
    return ColorRGBA(
        r=COLORS.get(name, COLORS['white']).r,
        g=COLORS.get(name, COLORS['white']).g,
        b=COLORS.get(name, COLORS['white']).b,
        a=COLORS.get(name, COLORS['white']).a,
    )


def create_box_marker(
    marker_id: int,
    ns: str,
    pose: Pose,
    scale: Vector3,
    color: ColorRGBA,
    frame_id: str = 'world',
    lifetime_sec: int = 0,
) -> Marker:
    """Create a box marker.

    Args:
        marker_id: Unique marker ID within namespace.
        ns: Marker namespace.
        pose: Marker pose.
        scale: Box dimensions (x, y, z).
        color: Marker color.
        frame_id: Reference frame.
        lifetime_sec: Marker lifetime in seconds (0 = forever).

    Returns:
        Marker message.
    """
    marker = Marker()
    marker.header = Header(frame_id=frame_id)
    marker.ns = ns
    marker.id = marker_id
    marker.type = Marker.CUBE
    marker.action = Marker.ADD
    marker.pose = pose
    marker.scale = scale
    marker.color = color
    marker.lifetime = Duration(sec=lifetime_sec)
    return marker


def create_cylinder_marker(
    marker_id: int,
    ns: str,
    pose: Pose,
    radius: float,
    height: float,
    color: ColorRGBA,
    frame_id: str = 'world',
    lifetime_sec: int = 0,
) -> Marker:
    """Create a cylinder marker.

    Args:
        marker_id: Unique marker ID within namespace.
        ns: Marker namespace.
        pose: Marker pose.
        radius: Cylinder radius.
        height: Cylinder height.
        color: Marker color.
        frame_id: Reference frame.
        lifetime_sec: Marker lifetime in seconds (0 = forever).

    Returns:
        Marker message.
    """
    marker = Marker()
    marker.header = Header(frame_id=frame_id)
    marker.ns = ns
    marker.id = marker_id
    marker.type = Marker.CYLINDER
    marker.action = Marker.ADD
    marker.pose = pose
    marker.scale = Vector3(x=radius * 2.0, y=radius * 2.0, z=height)
    marker.color = color
    marker.lifetime = Duration(sec=lifetime_sec)
    return marker


def create_sphere_marker(
    marker_id: int,
    ns: str,
    pose: Pose,
    diameter: float,
    color: ColorRGBA,
    frame_id: str = 'world',
    lifetime_sec: int = 0,
) -> Marker:
    """Create a sphere marker.

    Args:
        marker_id: Unique marker ID within namespace.
        ns: Marker namespace.
        pose: Marker pose.
        diameter: Sphere diameter.
        color: Marker color.
        frame_id: Reference frame.
        lifetime_sec: Marker lifetime in seconds (0 = forever).

    Returns:
        Marker message.
    """
    marker = Marker()
    marker.header = Header(frame_id=frame_id)
    marker.ns = ns
    marker.id = marker_id
    marker.type = Marker.SPHERE
    marker.action = Marker.ADD
    marker.pose = pose
    marker.scale = Vector3(x=diameter, y=diameter, z=diameter)
    marker.color = color
    marker.lifetime = Duration(sec=lifetime_sec)
    return marker


def create_text_marker(
    marker_id: int,
    ns: str,
    pose: Pose,
    text: str,
    height: float = 0.03,
    color: ColorRGBA = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0),
    frame_id: str = 'world',
) -> Marker:
    """Create a text marker.

    Args:
        marker_id: Unique marker ID within namespace.
        ns: Marker namespace.
        pose: Marker pose.
        text: Text to display.
        height: Text height in meters.
        color: Text color.
        frame_id: Reference frame.

    Returns:
        Marker message.
    """
    marker = Marker()
    marker.header = Header(frame_id=frame_id)
    marker.ns = ns
    marker.id = marker_id
    marker.type = Marker.TEXT_VIEW_FACING
    marker.action = Marker.ADD
    marker.pose = pose
    marker.scale.z = height
    marker.color = color
    marker.text = text
    return marker


def create_delete_marker(marker_id: int, ns: str) -> Marker:
    """Create a marker deletion message.

    Args:
        marker_id: ID of marker to delete.
        ns: Namespace of marker to delete.

    Returns:
        Marker message with DELETE action.
    """
    marker = Marker()
    marker.ns = ns
    marker.id = marker_id
    marker.action = Marker.DELETE
    return marker


def _yaw_quaternion(yaw: float) -> Quaternion:
    """Create a quaternion from a yaw angle (rotation around Z).

    Args:
        yaw: Yaw angle in radians.

    Returns:
        Quaternion message.
    """
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def _mesh_orientation() -> Quaternion:
    """Return the quaternion for RPY(90, 0, 90) degrees.

    This rotation maps the SolidWorks conveyor mesh axes to our world frame:
    mesh-X (length) -> world-Y, mesh-Y (height) -> world-Z,
    mesh-Z (width) -> world-X.

    Returns:
        Quaternion for (0.5, 0.5, 0.5, 0.5).
    """
    return Quaternion(x=0.5, y=0.5, z=0.5, w=0.5)


# Original mesh bounding boxes (meters, from SolidWorks export)
_BASE_MESH_X = 6.0     # length
_BASE_MESH_Y = 1.0     # height
_BASE_MESH_Z = 0.9     # width
_BASE_MESH_Z_MIN = -0.6  # min Z in mesh frame
_BASE_MESH_Z_MAX = 0.3   # max Z in mesh frame
_BASE_MESH_Y_MAX = 0.5   # max Y in mesh frame (top of structure)

_BELT_MESH_X = 5.68    # length
_BELT_MESH_Y = 0.01    # thickness
_BELT_MESH_Z = 1.0     # width
_BELT_MESH_X_CENTER = 5.68 / 2.0  # mesh X center offset (origin at X=0)
_BELT_MESH_Y_CENTER = 0.01 / 2.0  # mesh Y center offset (origin at Y=0)


def create_conveyor_markers(
    length: float,
    width: float,
    height: float,
    pose: Pose,
    frame_id: str = 'world',
    base_height: float = 0.03,
) -> MarkerArray:
    """Create markers for a conveyor belt using imported 3D mesh models.

    Uses two separate mesh files from the sorting_robot_description package:
    - **conveyor_belt.STL**: the sliding belt surface where products travel.
    - **conveyor_base.STL**: the structural frame (legs, rollers, frame).

    The meshes originate from a SolidWorks model and are scaled non-uniformly
    to match the target conveyor dimensions.  A rotation of RPY(90, 0, 90)
    degrees maps the mesh axes to our world frame convention (belt along Y).

    Args:
        length: Conveyor length in meters (along Y-axis).
        width: Conveyor width in meters (along X-axis).
        height: Conveyor belt thickness in meters.
        pose: Conveyor center pose (center of belt surface).
        frame_id: Reference frame.
        base_height: Unused (base height is derived from the mesh geometry).

    Returns:
        MarkerArray with conveyor visualization.
    """
    markers = MarkerArray()
    cx = pose.position.x
    cy = pose.position.y
    cz = pose.position.z
    mesh_quat = _mesh_orientation()

    # ── Belt surface mesh (sliding section) ───────────────────────────
    # Scale factors map mesh coords to target dimensions.
    belt_sx = length / _BELT_MESH_X    # mesh X -> world Y (length)
    belt_sy = height / _BELT_MESH_Y    # mesh Y -> world Z (thickness)
    belt_sz = width / _BELT_MESH_Z     # mesh Z -> world X (width)

    # Mesh origin is at corner (X=0, Y=0, Z=-0.5), so center offsets:
    #   world Y offset = mesh X center * sx
    #   world Z offset = mesh Y center * sy
    belt_pose = Pose()
    belt_pose.position.x = cx
    belt_pose.position.y = cy - _BELT_MESH_X_CENTER * belt_sx
    belt_pose.position.z = cz - _BELT_MESH_Y_CENTER * belt_sy
    belt_pose.orientation = mesh_quat

    belt = Marker()
    belt.header = Header(frame_id=frame_id)
    belt.ns = 'conveyor_belt'
    belt.id = 0
    belt.type = Marker.MESH_RESOURCE
    belt.action = Marker.ADD
    belt.mesh_resource = (
        'package://sorting_robot_description/meshes/conveyor_belt.STL'
    )
    belt.pose = belt_pose
    belt.scale = Vector3(x=belt_sx, y=belt_sy, z=belt_sz)
    belt.color = ColorRGBA(r=0.15, g=0.15, b=0.15, a=1.0)
    belt.mesh_use_embedded_materials = False
    belt.lifetime = Duration(sec=0)
    markers.markers.append(belt)

    # ── Base frame mesh (support structure) ───────────────────────────
    base_sx = length / _BASE_MESH_X    # mesh X -> world Y (length)
    base_sy = length / _BASE_MESH_X    # mesh Y -> world Z (height, uniform with length)
    base_sz = width / _BASE_MESH_Z     # mesh Z -> world X (width)

    # Mesh Z center is asymmetric (-0.6 to 0.3); compensate so width
    # is centred on the conveyor X position.
    mesh_z_center = (_BASE_MESH_Z_MIN + _BASE_MESH_Z_MAX) / 2.0
    base_world_x_offset = mesh_z_center * base_sz

    # Align base top (mesh Y max) with belt bottom.
    belt_bottom = cz - height / 2.0
    base_top_from_origin = _BASE_MESH_Y_MAX * base_sy

    base_pose = Pose()
    base_pose.position.x = cx - base_world_x_offset
    base_pose.position.y = cy
    base_pose.position.z = belt_bottom - base_top_from_origin
    base_pose.orientation = mesh_quat

    base = Marker()
    base.header = Header(frame_id=frame_id)
    base.ns = 'conveyor_base'
    base.id = 0
    base.type = Marker.MESH_RESOURCE
    base.action = Marker.ADD
    base.mesh_resource = (
        'package://sorting_robot_description/meshes/conveyor_base.STL'
    )
    base.pose = base_pose
    base.scale = Vector3(x=base_sx, y=base_sy, z=base_sz)
    base.color = COLORS['silver']
    base.mesh_use_embedded_materials = False
    base.lifetime = Duration(sec=0)
    markers.markers.append(base)

    # ── Direction arrow (on belt surface, shows +Y movement) ──────────
    arrow_pose = Pose()
    arrow_pose.position.x = cx
    arrow_pose.position.y = cy
    arrow_pose.position.z = cz + height / 2.0 + 0.005
    arrow_pose.orientation = _yaw_quaternion(math.pi / 2.0)
    arrow = Marker()
    arrow.header = Header(frame_id=frame_id)
    arrow.ns = 'conveyor_belt'
    arrow.id = 1
    arrow.type = Marker.ARROW
    arrow.action = Marker.ADD
    arrow.pose = arrow_pose
    arrow.scale = Vector3(x=0.15, y=0.02, z=0.02)
    arrow.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.7)
    arrow.lifetime = Duration(sec=0)
    markers.markers.append(arrow)

    return markers


def create_product_markers(
    marker_id: int,
    pose: Pose,
    shape: str,
    color_name: str,
    size: float,
    product_type: str = '',
    frame_id: str = 'world',
) -> List[Marker]:
    """Create markers for a product with shape and label.

    Args:
        marker_id: Base marker ID (uses marker_id and marker_id + 1000 for label).
        pose: Product pose.
        shape: Product shape ('cube', 'cylinder', 'sphere').
        color_name: Color name.
        size: Product size in meters.
        product_type: Product type name for label.
        frame_id: Reference frame.

    Returns:
        List of Markers (shape + text label).
    """
    color = get_color(color_name)
    result = []

    # Shape marker
    if shape == 'cylinder':
        result.append(create_cylinder_marker(
            marker_id=marker_id,
            ns='products',
            pose=pose,
            radius=size / 2.0,
            height=size,
            color=color,
            frame_id=frame_id,
        ))
    elif shape == 'sphere':
        result.append(create_sphere_marker(
            marker_id=marker_id,
            ns='products',
            pose=pose,
            diameter=size,
            color=color,
            frame_id=frame_id,
        ))
    else:  # Default to cube
        result.append(create_box_marker(
            marker_id=marker_id,
            ns='products',
            pose=pose,
            scale=Vector3(x=size, y=size, z=size),
            color=color,
            frame_id=frame_id,
        ))

    # Text label above the product
    if product_type:
        label_pose = Pose()
        label_pose.position.x = pose.position.x
        label_pose.position.y = pose.position.y
        label_pose.position.z = pose.position.z + size / 2.0 + 0.025
        label_pose.orientation.w = 1.0
        label = create_text_marker(
            marker_id=marker_id + 1000,
            ns='product_labels',
            pose=label_pose,
            text=product_type,
            height=0.02,
            color=ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9),
            frame_id=frame_id,
        )
        result.append(label)

    return result


def create_product_marker(
    marker_id: int,
    pose: Pose,
    shape: str,
    color_name: str,
    size: float,
    frame_id: str = 'world',
) -> Marker:
    """Create a single marker for a product (legacy API).

    Args:
        marker_id: Unique marker ID.
        pose: Product pose.
        shape: Product shape ('cube', 'cylinder', 'sphere').
        color_name: Color name.
        size: Product size in meters.
        frame_id: Reference frame.

    Returns:
        Marker for the product.
    """
    color = get_color(color_name)

    if shape == 'cylinder':
        return create_cylinder_marker(
            marker_id=marker_id,
            ns='products',
            pose=pose,
            radius=size / 2.0,
            height=size,
            color=color,
            frame_id=frame_id,
        )
    elif shape == 'sphere':
        return create_sphere_marker(
            marker_id=marker_id,
            ns='products',
            pose=pose,
            diameter=size,
            color=color,
            frame_id=frame_id,
        )
    else:  # Default to cube
        return create_box_marker(
            marker_id=marker_id,
            ns='products',
            pose=pose,
            scale=Vector3(x=size, y=size, z=size),
            color=color,
            frame_id=frame_id,
        )


def create_bin_markers(
    bins: List[Tuple[str, Pose, Vector3, str]],
    frame_id: str = 'world',
    wall_thickness: float = 0.003,
) -> MarkerArray:
    """Create thin-walled open-top bin markers.

    Each bin is rendered as 5 thin boxes: 1 bottom + 4 walls (no lid),
    forming a realistic container that products can be placed into.

    Args:
        bins: List of (bin_id, pose, size, color_name) tuples.
              pose is the bin center, size is outer dimensions.
        frame_id: Reference frame.
        wall_thickness: Thickness of walls and bottom in meters.

    Returns:
        MarkerArray with bin visualizations.
    """
    markers = MarkerArray()
    wt = wall_thickness

    for i, (bin_id, pose, size, color_name) in enumerate(bins):
        color = get_color(color_name)
        color.a = 0.8
        cx = pose.position.x
        cy = pose.position.y
        cz = pose.position.z
        sx, sy, sz = size.x, size.y, size.z
        base_id = i * 10  # 10 IDs per bin

        # Bottom plate
        bottom_pose = Pose()
        bottom_pose.position.x = cx
        bottom_pose.position.y = cy
        bottom_pose.position.z = cz - sz / 2.0 + wt / 2.0
        bottom_pose.orientation.w = 1.0
        markers.markers.append(create_box_marker(
            marker_id=base_id,
            ns='bins',
            pose=bottom_pose,
            scale=Vector3(x=sx, y=sy, z=wt),
            color=color,
            frame_id=frame_id,
        ))

        # 4 walls: +X, -X, +Y, -Y
        wall_h = sz - wt  # wall height (above bottom)
        wall_z = cz - sz / 2.0 + wt + wall_h / 2.0
        walls = [
            # (+X wall) — along Y, at +X edge
            (cx + sx / 2.0 - wt / 2.0, cy, wall_z,
             Vector3(x=wt, y=sy, z=wall_h)),
            # (-X wall) — along Y, at -X edge
            (cx - sx / 2.0 + wt / 2.0, cy, wall_z,
             Vector3(x=wt, y=sy, z=wall_h)),
            # (+Y wall) — along X, at +Y edge
            (cx, cy + sy / 2.0 - wt / 2.0, wall_z,
             Vector3(x=sx - 2 * wt, y=wt, z=wall_h)),
            # (-Y wall) — along X, at -Y edge
            (cx, cy - sy / 2.0 + wt / 2.0, wall_z,
             Vector3(x=sx - 2 * wt, y=wt, z=wall_h)),
        ]
        for j, (wx, wy, wz, wscale) in enumerate(walls):
            wall_pose = Pose()
            wall_pose.position.x = wx
            wall_pose.position.y = wy
            wall_pose.position.z = wz
            wall_pose.orientation.w = 1.0
            markers.markers.append(create_box_marker(
                marker_id=base_id + 1 + j,
                ns='bins',
                pose=wall_pose,
                scale=wscale,
                color=color,
                frame_id=frame_id,
            ))

        # Label above bin
        label_pose = Pose()
        label_pose.position.x = cx
        label_pose.position.y = cy
        label_pose.position.z = cz + sz / 2.0 + 0.03
        label_pose.orientation.w = 1.0
        markers.markers.append(create_text_marker(
            marker_id=base_id + 5,
            ns='bins',
            pose=label_pose,
            text=bin_id,
            frame_id=frame_id,
        ))

    return markers
