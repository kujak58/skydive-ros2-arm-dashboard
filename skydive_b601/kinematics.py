"""Kinematics of the arm's tool frame from the URDF, in numpy (no pinocchio).

``Chain`` reads the joints from the base link to the tool link (Seeed's
``end_link``: the tip of the stock gripper). The moving joints of the chain
must be arm joints of the YAML; their limits come from the YAML.

``Chain.plan_jog`` turns a Cartesian step (a straight line, and a rotation
about the base axes at the tool point) into joint positions to stream at a
fixed rate. It refuses the whole step rather than doing part of it: when a
pose on the way cannot be reached, or a joint would have to move faster than
its ``max_velocity_rad_s`` (near a singularity).
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .config import ArmConfig
from .errors import ConfigError

MOVING = ("revolute", "continuous")


# A jog step is slowed down to keep every joint within its speed, at most this much
MAX_SLOWDOWN = 10.0
# A jog step is solved (IK) at every this many waypoints, and the last; the
# joints go in a straight line between (a few mm of the path at jog speeds).
# On a busy Jetson each solve took milliseconds: a press waited on them all
IK_EVERY = 4


class PlanError(ValueError):
    """A jog that cannot be done. Nothing was sent; the text says why."""


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF rpy: rotate about x (roll), then y (pitch), then z (yaw), fixed axes."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def rotation_about(vector: np.ndarray) -> np.ndarray:
    """The rotation matrix of a rotation vector (axis * angle, rad)."""
    vector = np.asarray(vector, dtype=float)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    x, y, z = vector / angle
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def rotation_vector(matrix: np.ndarray) -> np.ndarray:
    """The rotation vector of a rotation matrix (inverse of ``rotation_about``)."""
    cos = max(-1.0, min(1.0, (float(np.trace(matrix)) - 1.0) / 2.0))
    angle = math.acos(cos)
    if angle < 1e-9:
        return np.zeros(3)
    if angle > math.pi - 1e-6:  # half a turn: R = 2 a a^T - I
        outer = (matrix + np.eye(3)) / 2.0
        i = int(np.argmax(np.diag(outer)))
        axis = outer[:, i] / math.sqrt(outer[i, i])
        return axis / np.linalg.norm(axis) * angle
    w = np.array(
        [matrix[2, 1] - matrix[1, 2], matrix[0, 2] - matrix[2, 0], matrix[1, 0] - matrix[0, 1]]
    )
    return w / (2.0 * math.sin(angle)) * angle


def rpy_of(matrix: np.ndarray) -> tuple[float, float, float]:
    """Roll, pitch, yaw (rad) of a rotation matrix, as in URDF rpy."""
    pitch = math.asin(max(-1.0, min(1.0, -float(matrix[2, 0]))))
    roll = math.atan2(float(matrix[2, 1]), float(matrix[2, 2]))
    yaw = math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))
    return roll, pitch, yaw


def _transform(rotation: np.ndarray, translation) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = translation
    return t


@dataclass(frozen=True)
class _Joint:
    name: str
    child: str
    origin: np.ndarray  # 4x4 from the parent link
    axis: np.ndarray | None  # unit vector in the joint frame; None when fixed


@dataclass(frozen=True)
class IKParams:
    max_iterations: int = 60
    damping: float = 0.02  # damped least squares lambda
    rotation_weight: float = 0.3  # m per rad in the error the solver minimizes
    max_step_rad: float = 0.3  # largest joint change per iteration (norm)
    position_tolerance_m: float = 1e-3
    rotation_tolerance_rad: float = 0.01


@dataclass(frozen=True)
class IKResult:
    positions: np.ndarray  # chain order, inside the YAML limits
    position_error_m: float
    rotation_error_rad: float
    converged: bool


@dataclass(frozen=True)
class JogPlan:
    waypoints: list[np.ndarray]  # chain order, one per period after the start
    duration_s: float


class Chain:
    def __init__(self, joints: list[_Joint], config: ArmConfig, base: str, tip: str) -> None:
        self._joints = joints
        self.base = base
        self.tip = tip
        self.names = tuple(j.name for j in joints if j.axis is not None)
        self.lower = np.array([config.joint(n).lower_rad for n in self.names])
        self.upper = np.array([config.joint(n).upper_rad for n in self.names])
        self.max_velocity = np.array([config.joint(n).max_velocity_rad_s for n in self.names])

    @classmethod
    def from_urdf(
        cls,
        urdf: str | Path,
        config: ArmConfig,
        base: str = "base_link",
        tip: str = "end_link",
    ) -> Chain:
        """``urdf``: a path, or the URDF text itself."""
        text = str(urdf)
        if not text.lstrip().startswith("<"):
            try:
                text = Path(urdf).read_text()
            except OSError as exc:
                raise ConfigError(f"cannot read URDF {urdf}: {exc}") from exc
        try:
            root = ET.fromstring(text)
        except ET.ParseError as exc:
            raise ConfigError(f"URDF is not valid XML: {exc}") from exc
        by_child = {}
        for j in root.iter("joint"):
            child = j.find("child").get("link")
            by_child[child] = j
        chain = []
        link = tip
        while link != base:
            j = by_child.get(link)
            if j is None:
                raise ConfigError(f"URDF: no joints from {base!r} to {tip!r} (stuck at {link!r})")
            chain.append(j)
            link = j.find("parent").get("link")
        joints = []
        for j in reversed(chain):
            name, kind = j.get("name"), j.get("type")
            origin = j.find("origin")
            xyz = [
                float(v)
                for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()
            ]
            rpy = [
                float(v)
                for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()
            ]
            axis = None
            if kind in MOVING:
                if name not in config.joint_names:
                    raise ConfigError(
                        f"URDF joint {name!r} moves the tool but is not in the arm YAML"
                    )
                axis_el = j.find("axis")
                axis = np.array(
                    [
                        float(v)
                        for v in (axis_el.get("xyz") if axis_el is not None else "1 0 0").split()
                    ]
                )
                axis = axis / np.linalg.norm(axis)
            elif kind != "fixed":
                raise ConfigError(
                    f"URDF joint {name!r} ({kind}) between base and tool is not supported"
                )
            joints.append(
                _Joint(name, j.find("child").get("link"), _transform(rpy_matrix(*rpy), xyz), axis)
            )
        return cls(joints, config, base, tip)

    # Conversions

    def vector(self, positions: dict[str, float]) -> np.ndarray:
        return np.array([positions[n] for n in self.names], dtype=float)

    def named(self, q: np.ndarray) -> dict[str, float]:
        return {n: float(v) for n, v in zip(self.names, q, strict=True)}

    # Forward kinematics

    def frames(self, q: np.ndarray) -> list[tuple[str, np.ndarray]]:
        """Each link of the chain with its pose in the base frame, base first."""
        t = np.eye(4)
        out = [(self.base, t)]
        i = 0
        for j in self._joints:
            t = t @ j.origin
            if j.axis is not None:
                t = t @ _transform(rotation_about(j.axis * q[i]), np.zeros(3))
                i += 1
            out.append((j.child, t))
        return out

    def joint_axes(self) -> list[tuple[str, np.ndarray]]:
        """Each movable joint, in chain order: its child link and its axis in
        that link's frame."""
        return [(j.child, j.axis) for j in self._joints if j.axis is not None]

    def forward(self, q: np.ndarray) -> np.ndarray:
        """4x4 pose of the tool in the base frame."""
        return self.frames(q)[-1][1]

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        """6 x n: tool linear velocity (top) and angular velocity, base frame."""
        t = np.eye(4)
        axes, points = [], []
        i = 0
        for j in self._joints:
            t = t @ j.origin
            if j.axis is not None:
                axes.append(t[:3, :3] @ j.axis)
                points.append(t[:3, 3].copy())
                t = t @ _transform(rotation_about(j.axis * q[i]), np.zeros(3))
                i += 1
        tip = t[:3, 3]
        jac = np.zeros((6, len(axes)))
        for k, (axis, point) in enumerate(zip(axes, points, strict=True)):
            jac[:3, k] = np.cross(axis, tip - point)
            jac[3:, k] = axis
        return jac

    # Inverse kinematics

    def solve(
        self, target: np.ndarray, start: np.ndarray, params: IKParams | None = None
    ) -> IKResult:
        p = params or IKParams()
        q = np.clip(np.asarray(start, dtype=float), self.lower, self.upper)
        weights = np.array([1.0, 1.0, 1.0] + [p.rotation_weight] * 3)
        for _ in range(p.max_iterations + 1):
            pose = self.forward(q)
            e_pos = target[:3, 3] - pose[:3, 3]
            e_rot = rotation_vector(target[:3, :3] @ pose[:3, :3].T)
            pos_err, rot_err = float(np.linalg.norm(e_pos)), float(np.linalg.norm(e_rot))
            if pos_err <= p.position_tolerance_m and rot_err <= p.rotation_tolerance_rad:
                return IKResult(q, pos_err, rot_err, True)
            jac = weights[:, None] * self.jacobian(q)
            error = weights * np.concatenate([e_pos, e_rot])
            step = jac.T @ np.linalg.solve(jac @ jac.T + p.damping**2 * np.eye(6), error)
            norm = float(np.linalg.norm(step))
            if norm > p.max_step_rad:
                step *= p.max_step_rad / norm
            q = np.clip(q + step, self.lower, self.upper)
        return IKResult(q, pos_err, rot_err, False)

    def plan_jog(
        self,
        start: np.ndarray,
        translation_m,
        rotation_rad,
        linear_speed_m_s: float,
        angular_speed_rad_s: float,
        rate_hz: float,
        params: IKParams | None = None,
    ) -> JogPlan:
        """Joint positions, one per 1/rate_hz, that move the tool from its pose
        at ``start`` by ``translation_m`` (base frame) and ``rotation_rad`` (a
        rotation vector about the base axes, at the tool point). Starts and
        ends at rest. Raises PlanError."""
        dp = np.asarray(translation_m, dtype=float)
        dr = np.asarray(rotation_rad, dtype=float)
        if dp.shape != (3,) or dr.shape != (3,) or not np.all(np.isfinite([*dp, *dr])):
            raise PlanError("translation and rotation must be 3 finite numbers each")
        start = np.asarray(start, dtype=float)
        pose = self.forward(start)
        distance, angle = float(np.linalg.norm(dp)), float(np.linalg.norm(dr))
        if distance == 0 and angle == 0:
            raise PlanError("empty step")
        # Smoothstep (peak speed 1.5 x average): the average speed is the one asked.
        # A step some joint cannot keep up with is planned again, slower: only
        # one that would need it MAX_SLOWDOWN times slower (a singularity) is refused.
        duration = max(distance / linear_speed_m_s, angle / angular_speed_rad_s, 0.1)
        slowest = duration * MAX_SLOWDOWN
        while True:
            waypoints, over = self._jog_path(start, pose, dp, dr, duration, rate_hz, params)
            if over is None:
                return JogPlan(waypoints, duration)
            i, ratio = over
            if duration * ratio * 1.05 > slowest:
                speed = ratio * self.max_velocity[i]
                raise PlanError(
                    f"too close to a singularity: {self.names[i]} would need "
                    f"{speed:.1f} rad/s (max {self.max_velocity[i]:g}). Try another pose"
                )
            duration *= ratio * 1.05

    def _jog_path(self, start, pose, dp, dr, duration, rate_hz, params):
        """The waypoints, and (joint, speed / its max) for the joint most over
        its speed, or None when every joint keeps up. Raises PlanError."""
        steps = max(2, math.ceil(duration * rate_hz))
        dt = duration / steps
        q, solved_at = start, 0
        waypoints, worst = [], (0, 1.0)
        for k in sorted({*range(IK_EVERY, steps, IK_EVERY), steps}):
            t = k / steps
            s = 3 * t * t - 2 * t * t * t
            target = _transform(rotation_about(dr * s) @ pose[:3, :3], pose[:3, 3] + dp * s)
            result = self.solve(target, q, params)
            if not result.converged:
                raise PlanError(self._unreachable(result, k == steps))
            span = k - solved_at
            for j in range(1, span + 1):
                waypoints.append(q + (result.positions - q) * (j / span))
            ratios = np.abs(result.positions - q) / (dt * span) / self.max_velocity
            i = int(np.argmax(ratios))
            if ratios[i] > worst[1]:
                worst = (i, float(ratios[i]))
            q, solved_at = result.positions, k
        return waypoints, (worst if worst[1] > 1.0 else None)

    def _unreachable(self, result: IKResult, at_end: bool) -> str:
        at_limit = [
            n
            for n, v, lo, hi in zip(
                self.names, result.positions, self.lower, self.upper, strict=True
            )
            if v <= lo + 1e-6 or v >= hi - 1e-6
        ]
        where = "" if at_end else " on the way"
        why = f": {', '.join(at_limit)} at the limit" if at_limit else ""
        return (
            f"out of reach{where} ({result.position_error_m * 1000:.0f} mm, "
            f"{math.degrees(result.rotation_error_rad):.0f} deg off){why}"
        )
