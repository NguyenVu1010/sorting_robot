# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Analytical inverse kinematics for the 4-DOF sorting robot arm.

The solver assumes a planar arm with:
- Joint 0: base rotation about Z (turntable)
- Joint 1: shoulder pitch
- Joint 2: elbow pitch
- Joint 3: wrist pitch (keeps suction cup pointing downward)

All geometry constants must match the URDF.
"""

import math
from typing import List


class ArmKinematics:
    """Analytical IK solver for the sorting robot arm.

    Args:
        base_z: Height of the robot base above world origin.
        shoulder_dz: Vertical offset from base to shoulder joint.
        l1: Length of upper arm (shoulder to elbow).
        l2: Length of forearm (elbow to wrist).
        l3: Length of end-effector (wrist to suction cup tip).
    """

    # Joint limits from URDF
    JOINT_LIMITS = [
        (-3.14, 3.14),   # joint_0
        (0.0, 3.14),     # joint_1
        (-1.57, 1.57),   # joint_2
        (-1.57, 1.57),   # joint_3
    ]

    def __init__(
        self,
        base_z: float = 0.25,
        shoulder_dz: float = 0.05,
        l1: float = 0.200,
        l2: float = 0.150,
        l3: float = 0.050,
    ) -> None:
        self._shoulder_z = base_z + shoulder_dz
        self._l1 = l1
        self._l2 = l2
        self._l3 = l3

    def compute_ik(self, tx: float, ty: float, tz: float) -> List[float]:
        """Compute joint angles for TCP at (tx, ty, tz) pointing down.

        Args:
            tx: Target X in world frame.
            ty: Target Y in world frame.
            tz: Target Z in world frame.

        Returns:
            Joint values [j0, j1, j2, j3].

        Raises:
            ValueError: If the position is unreachable.
        """
        j0 = math.atan2(tx, -ty)
        R = math.sqrt(tx ** 2 + ty ** 2)
        V = tz - self._shoulder_z + self._l3
        D = (R ** 2 + V ** 2 - self._l1 ** 2 - self._l2 ** 2) / (
            2.0 * self._l1 * self._l2
        )
        if abs(D) > 1.0:
            raise ValueError(
                f'Position ({tx:.3f}, {ty:.3f}, {tz:.3f}) unreachable'
            )
        j2 = -math.acos(max(-1.0, min(1.0, D)))
        j1 = math.atan2(V, R) - math.atan2(
            self._l2 * math.sin(j2), self._l1 + self._l2 * math.cos(j2),
        )
        j3 = -math.pi / 2.0 - j1 - j2

        joints = [j0, j1, j2, j3]
        for i, (lo, hi) in enumerate(self.JOINT_LIMITS):
            joints[i] = max(lo, min(hi, joints[i]))
        # Recompute j3 after clamping j1, j2 to keep suction pointing down
        joints[3] = max(
            self.JOINT_LIMITS[3][0],
            min(self.JOINT_LIMITS[3][1],
                -math.pi / 2.0 - joints[1] - joints[2]),
        )
        return joints
