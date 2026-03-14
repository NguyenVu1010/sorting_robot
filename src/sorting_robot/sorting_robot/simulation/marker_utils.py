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


def create_conveyor_markers(
    length: float,
    width: float,
    height: float,
    pose: Pose,
    frame_id: str = 'world',
) -> MarkerArray:
    """Create markers representing a conveyor belt running along Y-axis.

    The conveyor belt is oriented along the Y-axis with legs and side rails.

    Args:
        length: Conveyor length in meters (along Y-axis).
        width: Conveyor width in meters (along X-axis).
        height: Conveyor belt thickness in meters.
        pose: Conveyor center pose.
        frame_id: Reference frame.

    Returns:
        MarkerArray with conveyor visualization.
    """
    markers = MarkerArray()
    cx = pose.position.x
    cy = pose.position.y
    cz = pose.position.z

    # Belt surface (long axis along Y)
    belt_pose = Pose()
    belt_pose.position.x = cx
    belt_pose.position.y = cy
    belt_pose.position.z = cz
    belt_pose.orientation.w = 1.0
    belt = create_box_marker(
        marker_id=0,
        ns='conveyor',
        pose=belt_pose,
        scale=Vector3(x=width, y=length, z=height),
        color=COLORS['dark_grey'],
        frame_id=frame_id,
    )
    markers.markers.append(belt)

    # Side rails (along Y, on both sides of belt in X)
    for i, x_offset in enumerate([width / 2.0 + 0.01, -width / 2.0 - 0.01]):
        rail_pose = Pose()
        rail_pose.position.x = cx + x_offset
        rail_pose.position.y = cy
        rail_pose.position.z = cz + height
        rail_pose.orientation.w = 1.0
        rail = create_box_marker(
            marker_id=1 + i,
            ns='conveyor',
            pose=rail_pose,
            scale=Vector3(x=0.01, y=length, z=height * 2.0),
            color=COLORS['silver'],
            frame_id=frame_id,
        )
        markers.markers.append(rail)

    # Support legs (4 legs at corners)
    leg_height = cz - height / 2.0
    if leg_height > 0.01:
        leg_positions = [
            (cx - width / 2.0, cy - length / 2.0 + 0.05),
            (cx + width / 2.0, cy - length / 2.0 + 0.05),
            (cx - width / 2.0, cy + length / 2.0 - 0.05),
            (cx + width / 2.0, cy + length / 2.0 - 0.05),
        ]
        for i, (lx, ly) in enumerate(leg_positions):
            leg_pose = Pose()
            leg_pose.position.x = lx
            leg_pose.position.y = ly
            leg_pose.position.z = leg_height / 2.0
            leg_pose.orientation.w = 1.0
            leg = create_box_marker(
                marker_id=3 + i,
                ns='conveyor',
                pose=leg_pose,
                scale=Vector3(x=0.02, y=0.02, z=leg_height),
                color=COLORS['silver'],
                frame_id=frame_id,
            )
            markers.markers.append(leg)

    # Direction arrow (shows belt movement direction along +Y)
    arrow_pose = Pose()
    arrow_pose.position.x = cx
    arrow_pose.position.y = cy
    arrow_pose.position.z = cz + height + 0.005
    arrow_pose.orientation = _yaw_quaternion(math.pi / 2.0)
    arrow = Marker()
    arrow.header = Header(frame_id=frame_id)
    arrow.ns = 'conveyor'
    arrow.id = 7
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
