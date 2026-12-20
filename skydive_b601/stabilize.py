"""Keep the gripper's pitch while the arm catches up with its goals.

On the B601-DM, joint2, joint3 and joint4 turn about parallel axes, so the
gripper's pitch is the sum of the three (with each axis's sign). joint2 and
joint3 carry the arm's weight and follow a goal late; joint4, a small motor
with little to carry, gets there at once: the wrist turned first and the
arm came after. The stabilizer sends joint4 its goal shifted by how far the
other two are behind (measured), so the gripper's pitch follows the plan
while they move, and makes up for their droop when they stand.
"""

from __future__ import annotations

import math
from collections.abc import Mapping

import numpy as np

from .kinematics import Chain

# The most the wrist is turned away from its goal to make up for the others
MAX_CORRECTION_RAD = math.radians(20.0)
# Axes this close to parallel (|cos|) count as the same pitch axis
PARALLEL_COS = 0.999


class WristStabilizer:
    def __init__(
        self,
        wrist: str,
        signs: Mapping[str, float],
        lower_rad: float,
        upper_rad: float,
        max_correction_rad: float = MAX_CORRECTION_RAD,
    ) -> None:
        """``signs``: the joints before ``wrist`` whose axes are parallel to
        its own, each +1 or -1 (same or opposite direction)."""
        self.wrist = wrist
        self.signs = dict(signs)
        self._lower, self._upper = lower_rad, upper_rad
        self._max = max_correction_rad

    @classmethod
    def from_chain(cls, chain: Chain, wrist: str = "joint4") -> WristStabilizer:
        names = list(chain.names)
        if wrist not in names:
            raise ValueError(f"no joint {wrist!r} in the chain")
        frames = dict(chain.frames(np.zeros(len(names))))
        axes = {
            name: frames[link][:3, :3] @ axis
            for name, (link, axis) in zip(names, chain.joint_axes(), strict=True)
        }
        signs = {}
        for name in names[: names.index(wrist)]:
            cos = float(np.dot(axes[name], axes[wrist]))
            if abs(cos) >= PARALLEL_COS:
                signs[name] = math.copysign(1.0, cos)
        i = names.index(wrist)
        return cls(wrist, signs, float(chain.lower[i]), float(chain.upper[i]))

    def __call__(
        self, goal: Mapping[str, float], measured: Mapping[str, float]
    ) -> dict[str, float]:
        """``goal`` with the wrist's goal shifted by how far the parallel
        joints are behind theirs (joint rad; within the wrist's limits)."""
        out = dict(goal)
        if self.wrist not in goal:
            return out
        lag = sum(
            sign * (goal[name] - measured[name])
            for name, sign in self.signs.items()
            if name in goal and name in measured
        )
        correction = min(max(lag, -self._max), self._max)
        out[self.wrist] = min(max(goal[self.wrist] + correction, self._lower), self._upper)
        return out
