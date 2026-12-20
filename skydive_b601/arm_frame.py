"""EASY control: a jog step relative to the arm, not to the base axes.

The base-axis step (TRADITIONAL) keeps the gripper's direction fixed in the
room: LEFT turns the base (joint1) and the wrist turns back to hold the
direction, and a rotation about a base axis does something else once the
gripper has turned. Here the arm and the wrist are apart:

- forward: horizontally along the arm (out from the base's vertical axis)
- left: a straight line across the arm, the gripper turning with the arm so
  that it keeps pointing along it (the wrist does not turn back)
- up: vertically
- tilt (+ down): about the horizontal axis across the arm through the wrist
  (``pivot``, joint4 on the B601: that joint alone). The fingertips go down
  or up with it; they are not brought back: the next step goes down anyway
- twist: about the gripper's pointing axis (the tool's x; joint6 on the B601)

``arm_frame_step`` turns one into the base-frame step ``Chain.plan_jog`` takes.
"""

from __future__ import annotations

import math

import numpy as np

from .kinematics import PlanError, rotation_about, rotation_vector

# Over the base's axis "along the arm" has no direction
MIN_RADIUS_M = 0.05
_UP = np.array([0.0, 0.0, 1.0])


def arm_frame_step(
    pose: np.ndarray, translation_m, rotation_rad, pivot=None
) -> tuple[np.ndarray, np.ndarray]:
    """The base-frame (translation, rotation vector) of a step from the tool
    pose ``pose`` (4x4, base frame): ``translation_m`` = (forward, left, up),
    ``rotation_rad`` = (twist, tilt, 0). ``pivot``: the point the tilt turns
    about (the wrist), in the base frame; None: the fingertips. Raises
    PlanError."""
    move = np.asarray(translation_m, dtype=float)
    turn = np.asarray(rotation_rad, dtype=float)
    if move.shape != (3,) or turn.shape != (3,) or not np.all(np.isfinite([*move, *turn])):
        raise PlanError("translation and rotation must be 3 finite numbers each")
    if turn[2] != 0.0:
        raise PlanError("relative to the arm: twist and tilt only (rotation_rad[2] must be 0)")
    position, rotation = pose[:3, 3], pose[:3, :3]
    radius = math.hypot(position[0], position[1])
    if radius < MIN_RADIUS_M:
        raise PlanError(
            f"the fingertips are over the base ({radius * 1000:.0f} mm from its axis): "
            "no direction along the arm. Move them away first (TRADITIONAL)"
        )
    heading = math.atan2(position[1], position[0])
    along = np.array([math.cos(heading), math.sin(heading), 0.0])
    across = np.array([-math.sin(heading), math.cos(heading), 0.0])  # left of the arm
    forward, left, up = move
    twist, tilt, _ = turn
    # Tilt about the axis across the arm (+ about the left one turns the
    # pointing axis down) through the pivot, which takes the fingertips along
    tilting = rotation_about(across * tilt)
    centre = position if pivot is None else np.asarray(pivot, dtype=float)
    target = centre + tilting @ (position - centre)
    target = target + forward * along + left * across + up * _UP
    if math.hypot(target[0], target[1]) < MIN_RADIUS_M:
        raise PlanError("that would take the fingertips over the base")
    # The gripper turns with the arm (to the new heading), so it keeps
    # pointing along it; twist about its own axis
    turn_with_arm = rotation_about(_UP * (math.atan2(target[1], target[0]) - heading))
    delta = turn_with_arm @ tilting @ rotation_about(rotation[:, 0] * twist)
    return target - position, rotation_vector(delta)


def tilt_and_twist(pose: np.ndarray) -> tuple[float, float]:
    """(tilt, twist) in rad of the tool pose ``pose``: tilt, how far its
    pointing axis is below the horizontal; twist, how far it has turned about
    that axis from level (its y axis across the arm)."""
    position, rotation = pose[:3, 3], pose[:3, :3]
    pointing, side = rotation[:, 0], rotation[:, 1]
    tilt = math.asin(max(-1.0, min(1.0, -float(pointing[2]))))
    heading = math.atan2(position[1], position[0])
    across = np.array([-math.sin(heading), math.cos(heading), 0.0])
    # The across axis, turned with the tilt: where the side axis is untwisted
    level = across - pointing * float(across @ pointing)
    if np.linalg.norm(level) < 1e-9:
        return tilt, 0.0
    level /= np.linalg.norm(level)
    twist = math.atan2(float(np.cross(level, side) @ pointing), float(level @ side))
    return tilt, twist
