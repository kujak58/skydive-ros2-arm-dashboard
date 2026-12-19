"""ROS-independent helpers: joint commands and the gripper.

Kept free of rclpy so they can be tested without a ROS graph.
"""

from collections.abc import Iterable, Sequence
from math import isfinite, nan


class RequestError(ValueError):
    """A ROS message that cannot become a driver call. The text says what to fix."""


class JointNames:
    """The arm's joint names (the YAML's, which are the URDF's) and commands to them."""

    def __init__(self, names: Iterable[str]):
        self.arm = tuple(names)

    def command(self, names: Sequence[str], positions: Sequence[float]) -> dict[str, float]:
        """``JointState`` fields -> ``{arm joint: rad}``.

        With names: any subset of joints in any order. Without names: every
        joint, in the YAML order (``self.arm``). Ranges and non-finite values
        are checked by skydive_b601, so its messages reach the caller unchanged.
        """
        if not names:
            if len(positions) != len(self.arm):
                raise RequestError(
                    f"a command without names needs {len(self.arm)} positions in "
                    f"this order: {list(self.arm)}; got {len(positions)}"
                )
            return dict(zip(self.arm, (float(v) for v in positions), strict=True))
        if len(names) != len(positions):
            raise RequestError(f"name has {len(names)} entries but position has {len(positions)}")
        out: dict[str, float] = {}
        for name, value in zip(names, positions, strict=True):
            if name not in self.arm:
                raise RequestError(f"unknown joint {name!r}; expected one of {list(self.arm)}")
            if name in out:
                raise RequestError(f"joint {name!r} appears twice")
            out[name] = float(value)
        return out


class Gripper:
    """The gripper joint (rad of its motor, ``lower_rad`` closed) as an opening
    (0 closed .. 1 fully open), and as the URDF's finger joints (m)."""

    def __init__(
        self,
        name: str,
        lower_rad: float,
        upper_rad: float,
        finger_joints: Sequence[str] = (),
        finger_travel_m: float = 0.05,
    ):
        self.name = name
        self.lower_rad = lower_rad
        self.upper_rad = upper_rad
        self.finger_joints = tuple(finger_joints)
        self.finger_travel_m = finger_travel_m

    def command(self, opening: float) -> dict[str, float]:
        """An opening -> ``{gripper: rad}``. Outside [0, 1] is rejected, not clamped."""
        opening = float(opening)
        if not isfinite(opening) or not 0.0 <= opening <= 1.0:
            raise RequestError(f"gripper opening must be in [0, 1] (0 closed), got {opening}")
        return {self.name: self.lower_rad + opening * (self.upper_rad - self.lower_rad)}

    def opening(self, position_rad: float) -> float:
        return (position_rad - self.lower_rad) / (self.upper_rad - self.lower_rad)

    def fingers(self, position_rad: float, velocity_rad_s: float) -> list[tuple[str, float, float]]:
        """``(name, m, m/s)`` of each finger joint; the second one mirrored.

        Clamped to the URDF's travel: a gripper zero a little off must not
        push the fingers past their limits in the robot model."""
        share = min(1.0, max(0.0, self.opening(position_rad)))
        position = share * self.finger_travel_m
        velocity = velocity_rad_s / (self.upper_rad - self.lower_rad) * self.finger_travel_m
        return [
            (name, sign * position, sign * velocity)
            for name, sign in zip(self.finger_joints, (1.0, -1.0), strict=False)
        ]


def or_nan(value: float | None) -> float:
    return nan if value is None else float(value)
