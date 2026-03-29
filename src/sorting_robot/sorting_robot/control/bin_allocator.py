# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Grid-based bin slot allocator for sorted products.

Computes the next available position inside a bin using a grid layout
with configurable margins and stacking support.
"""

from typing import Dict, List

from geometry_msgs.msg import Pose


class BinAllocator:
    """Allocates grid slots inside sorting bins.

    Products are placed in a grid pattern within each bin, stacking
    vertically when a layer is full.

    Args:
        bin_centers: Mapping of bin ID to [x, y, z] center coordinates.
        bin_sizes: Mapping of bin ID to [sx, sy, sz] inner dimensions.
    """

    def __init__(
        self,
        bin_centers: Dict[str, List[float]],
        bin_sizes: Dict[str, List[float]],
    ) -> None:
        self._centers = bin_centers
        self._sizes = bin_sizes
        self._slot_counts: Dict[str, int] = {}

    def allocate(self, bin_id: str, product_size: float) -> Pose:
        """Compute the next available position inside a bin.

        Args:
            bin_id: Target bin (e.g. ``'bin_a'`` or ``'bin_b'``).
            product_size: Product bounding size in metres.

        Returns:
            World-frame pose for the product center.
        """
        slot = self._slot_counts.get(bin_id, 0)
        self._slot_counts[bin_id] = slot + 1

        center = self._centers[bin_id]
        bsize = self._sizes[bin_id]

        margin = product_size * 0.6
        inner_x = max(bsize[0] - 2 * margin, product_size)
        inner_y = max(bsize[1] - 2 * margin, product_size)

        cols = max(1, int((inner_x + margin) / (product_size + 0.002)))
        rows = max(1, int((inner_y + margin) / (product_size + 0.002)))
        per_layer = cols * rows

        layer = slot // per_layer
        idx = slot % per_layer
        col = idx % cols
        row = idx // cols

        dx = (-inner_x / 2.0 + col * inner_x / (cols - 1)) if cols > 1 else 0.0
        dy = (-inner_y / 2.0 + row * inner_y / (rows - 1)) if rows > 1 else 0.0
        bin_bottom_z = center[2] + bsize[2] / 2.0
        dz = product_size / 2.0 + layer * product_size

        pose = Pose()
        pose.position.x = center[0] + dx
        pose.position.y = center[1] + dy
        pose.position.z = bin_bottom_z + dz
        pose.orientation.w = 1.0
        return pose
