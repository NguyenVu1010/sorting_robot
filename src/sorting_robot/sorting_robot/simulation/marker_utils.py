# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Utility functions for creating RViz visualization markers."""

from typing import List, Tuple

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, Vector3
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


def create_conveyor_markers(
    length: float,
    width: float,
    height: float,
    pose: Pose,
    frame_id: str = 'world',
) -> MarkerArray:
    """Create markers representing a conveyor belt.

    Args:
        length: Conveyor length in meters.
        width: Conveyor width in meters.
        height: Conveyor height in meters.
        pose: Conveyor center pose.
        frame_id: Reference frame.

    Returns:
        MarkerArray with conveyor visualization.
    """
    markers = MarkerArray()

    # Belt surface
    belt = create_box_marker(
        marker_id=0,
        ns='conveyor',
        pose=pose,
        scale=Vector3(x=length, y=width, z=height),
        color=COLORS['dark_grey'],
        frame_id=frame_id,
    )
    markers.markers.append(belt)

    # Side rails
    for i, y_offset in enumerate([width / 2.0 + 0.01, -width / 2.0 - 0.01]):
        rail_pose = Pose()
        rail_pose.position.x = pose.position.x
        rail_pose.position.y = pose.position.y + y_offset
        rail_pose.position.z = pose.position.z + height / 2.0
        rail_pose.orientation = pose.orientation
        rail = create_box_marker(
            marker_id=1 + i,
            ns='conveyor',
            pose=rail_pose,
            scale=Vector3(x=length, y=0.02, z=height),
            color=COLORS['grey'],
            frame_id=frame_id,
        )
        markers.markers.append(rail)

    return markers


def create_product_marker(
    marker_id: int,
    pose: Pose,
    shape: str,
    color_name: str,
    size: float,
    frame_id: str = 'world',
) -> Marker:
    """Create a marker for a product.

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
) -> MarkerArray:
    """Create markers for sorting bins.

    Args:
        bins: List of (bin_id, pose, size, color_name) tuples.
        frame_id: Reference frame.

    Returns:
        MarkerArray with bin visualizations.
    """
    markers = MarkerArray()

    for i, (bin_id, pose, size, color_name) in enumerate(bins):
        color = get_color(color_name)
        color.a = 0.6  # Semi-transparent

        bin_marker = create_box_marker(
            marker_id=i * 2,
            ns='bins',
            pose=pose,
            scale=size,
            color=color,
            frame_id=frame_id,
        )
        markers.markers.append(bin_marker)

        # Label
        label_pose = Pose()
        label_pose.position.x = pose.position.x
        label_pose.position.y = pose.position.y
        label_pose.position.z = pose.position.z + size.z / 2.0 + 0.05
        label_pose.orientation = pose.orientation
        label = create_text_marker(
            marker_id=i * 2 + 1,
            ns='bins',
            pose=label_pose,
            text=bin_id,
            frame_id=frame_id,
        )
        markers.markers.append(label)

    return markers
