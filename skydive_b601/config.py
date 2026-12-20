"""Arm YAML: motors, joint limits, safety thresholds and named poses.

Everything is validated here, when the file is loaded, so the control loop
never meets a bad value. Joint coordinates are the URDF's (rad); a joint's
motor angle is ``direction * position + offset_rad``. The gripper is one more
joint (rad of its motor, 0 closed) with ``control: force_pos``.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import yaml

from .errors import ConfigError

BACKENDS = ("damiao",)
INTERFACES = ("dm_serial", "socketcan")
# How a joint is driven while torque is on in position control.
#   position   position-velocity (Damiao POS_VEL): goal angle and speed limit
#   force_pos  position with a current limit (Damiao FORCE_POS): goal angle,
#              speed limit and force_ratio. For the gripper: it squeezes an
#              object with a bounded force instead of stalling at full current.
JOINT_CONTROLS = ("position", "force_pos")
# Damiao models that motorbridge 0.6 knows (add_damiao_motor).
DAMIAO_MODELS = (
    "3507", "4310", "4310P", "4340", "4340P", "6006", "6248P", "8006", "8009",
    "10010", "10010L", "G6215", "H3510", "H6220",
)  # fmt: skip


@dataclass(frozen=True)
class JointConfig:
    name: str
    motor_id: int
    feedback_id: int
    model: str
    lower_rad: float
    upper_rad: float
    max_velocity_rad_s: float  # speed limit sent with every goal (POS_VEL)
    direction: int = 1  # +1 or -1: motor angle sign relative to the URDF joint
    offset_rad: float = 0.0  # motor angle at joint position 0
    control: str = "position"  # one of JOINT_CONTROLS
    # force_pos only: the current limit as a share of the motor's maximum (0-1]
    force_ratio: float | None = None

    @property
    def uses_force(self) -> bool:
        """Driven in force_pos (the gripper)."""
        return self.control == "force_pos"

    @property
    def optional_in_poses(self) -> bool:
        """A force_pos joint (the gripper) may be left out of a pose: it keeps its goal."""
        return self.control == "force_pos"

    def to_motor(self, position_rad: float) -> float:
        return self.direction * position_rad + self.offset_rad

    def from_motor(self, motor_rad: float) -> float:
        return self.direction * (motor_rad - self.offset_rad)


@dataclass(frozen=True)
class ArmConfig:
    name: str
    backend: str
    interface: str
    port: str | None
    baud: int
    joints: tuple[JointConfig, ...]
    feedback_timeout_s: float
    limit_margin_rad: float
    temperature_warn_c: float
    temperature_limit_c: float
    pose_speed_rad_s: float
    poses: dict[str, dict[str, float]] = field(default_factory=dict)
    # pose -> groups of joints that move one group after the other on the way
    # there (move_to_pose, the driver's shutdown). Every joint is
    # in exactly one group. A pose not listed: every joint moves together.
    # A list stage: joints to the pose's values; a map stage {joint: rad or
    # (low, high)}: a waypoint on the way (see _pose_stages).
    pose_stages: dict[str, tuple[tuple[str, ...] | dict[str, float], ...]] = field(
        default_factory=dict
    )
    # Hold between two pose_stages groups, so the joints catch up with their goals
    pose_stage_pause_s: float = 0.0
    # The surface the base stands on (z in the base frame): no link may go
    # below it (collision.py). None: no floor
    floor_z_m: float | None = None
    path: Path | None = None

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(j.name for j in self.joints)

    @property
    def force_pos_joints(self) -> tuple[str, ...]:
        """Joints driven in force_pos (the gripper)."""
        return tuple(j.name for j in self.joints if j.control == "force_pos")

    def with_offsets(self, offsets: Mapping[str, float]) -> ArmConfig:
        """This config with these joints' offset_rad replaced (e.g. a zero set
        on the arm and kept in a file). Raises ConfigError."""
        unknown = sorted(set(offsets) - set(self.joint_names))
        if unknown:
            raise ConfigError(f"offsets: unknown joints {unknown}")
        for name, value in offsets.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ConfigError(f"offsets: {name} must be a number, got {value!r}")
            if not math.isfinite(value):
                raise ConfigError(f"offsets: {name} must be finite, got {value!r}")
        joints = tuple(
            replace(j, offset_rad=float(offsets[j.name])) if j.name in offsets else j
            for j in self.joints
        )
        return replace(self, joints=joints)

    def joint(self, name: str) -> JointConfig:
        for j in self.joints:
            if j.name == name:
                return j
        raise KeyError(name)

    @classmethod
    def load(cls, path: str | Path, port: str | None = None) -> ArmConfig:
        """Read and validate an arm YAML. ``port`` overrides the file's."""
        path = Path(path)
        try:
            data = yaml.safe_load(path.read_text())
        except OSError as exc:
            raise ConfigError(f"cannot read arm config {path}: {exc}") from exc
        except yaml.YAMLError as exc:
            raise ConfigError(f"{path}: not valid YAML: {exc}") from exc
        try:
            return cls.from_dict(data, port=port, path=path)
        except ConfigError as exc:
            raise ConfigError(f"{path}: {exc}") from exc

    @classmethod
    def from_dict(cls, data: Any, port: str | None = None, path: Path | None = None) -> ArmConfig:
        r = _Reader(data, "top level")
        backend = r.choice("backend", BACKENDS)
        interface = r.choice("interface", INTERFACES)
        joints = tuple(_joint(item, i, backend) for i, item in enumerate(r.items("joints")))
        names = [j.name for j in joints]
        dupes = sorted({n for n in names if names.count(n) > 1})
        if dupes:
            raise ConfigError(f"joints: duplicate names {dupes}")
        for key in ("motor_id", "feedback_id"):
            ids = [getattr(j, key) for j in joints]
            dupes = sorted({hex(i) for i in ids if ids.count(i) > 1})
            if dupes:
                raise ConfigError(f"joints: duplicate {key} {dupes}")
        overlap = {j.motor_id for j in joints} & {j.feedback_id for j in joints}
        if overlap:
            raise ConfigError(
                f"joints: {sorted(hex(i) for i in overlap)} used as both motor_id and feedback_id"
            )
        warn = r.number("temperature_warn_c")
        limit = r.number("temperature_limit_c")
        if not warn < limit:
            raise ConfigError(
                f"temperature_warn_c ({warn:g}) must be below temperature_limit_c ({limit:g})"
            )
        yaml_port = r.optional_str("port")
        config = cls(
            name=r.optional_str("name") or "",
            backend=backend,
            interface=interface,
            port=port or yaml_port,
            baud=r.integer("baud", positive=True),
            joints=joints,
            feedback_timeout_s=r.number("feedback_timeout_s", positive=True),
            limit_margin_rad=r.number("limit_margin_rad", nonnegative=True),
            temperature_warn_c=warn,
            temperature_limit_c=limit,
            pose_speed_rad_s=r.number("pose_speed_rad_s", positive=True),
            path=path,
        )
        poses = r.optional_dict("poses")
        config = cls(**{**config.__dict__, "poses": _poses(poses, config)})
        stages = _pose_stages(r.optional_dict("pose_stages"), config)
        pause = r.number("pose_stage_pause_s", default=0.0, nonnegative=True)
        floor = None if r.get("floor_z_m") is None else r.number("floor_z_m")
        config = cls(
            **{
                **config.__dict__,
                "pose_stages": stages,
                "pose_stage_pause_s": pause,
                "floor_z_m": floor,
            }
        )
        r.no_extra()
        return config

    def check_positions(self, positions: dict[str, float], what: str) -> None:
        """Raise ConfigError unless every value names a joint and lies in its limits."""
        for name, value in positions.items():
            try:
                joint = self.joint(name)
            except KeyError:
                raise ConfigError(
                    f"{what}: unknown joint {name!r} (joints: {list(self.joint_names)})"
                ) from None
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ConfigError(f"{what}: {name} must be a finite number, got {value!r}")
            if not joint.lower_rad <= value <= joint.upper_rad:
                raise ConfigError(
                    f"{what}: {name} = {value:g} rad is outside "
                    f"[{joint.lower_rad:g}, {joint.upper_rad:g}]"
                )


def _joint(data: Any, index: int, backend: str) -> JointConfig:
    r = _Reader(data, f"joints[{index}]")
    name = r.text("name")
    r.where = f"joint {name}"
    model = str(r.require("model"))
    if backend == "damiao" and model not in DAMIAO_MODELS:
        raise ConfigError(f"joint {name}: model {model!r} is not one of {DAMIAO_MODELS}")
    lower = r.number("lower_rad")
    upper = r.number("upper_rad")
    if not lower < upper:
        raise ConfigError(
            f"joint {name}: lower_rad ({lower:g}) must be below upper_rad ({upper:g})"
        )
    direction = r.get("direction", 1)
    if direction not in (1, -1) or isinstance(direction, bool):
        raise ConfigError(f"joint {name}: direction must be 1 or -1, got {direction!r}")
    control = r.get("control", "position")
    if control not in JOINT_CONTROLS:
        raise ConfigError(f"joint {name}: control must be one of {JOINT_CONTROLS}, got {control!r}")
    force_ratio = None
    if control == "force_pos":
        force_ratio = r.number("force_ratio", positive=True)
        if force_ratio > 1:
            raise ConfigError(f"joint {name}: force_ratio must be in (0, 1], got {force_ratio:g}")
    elif r.get("force_ratio") is not None:
        raise ConfigError(f"joint {name}: force_ratio is for control: force_pos only")
    joint = JointConfig(
        name=name,
        motor_id=r.integer("motor_id", positive=True),
        feedback_id=r.integer("feedback_id", nonnegative=True),
        model=model,
        lower_rad=lower,
        upper_rad=upper,
        max_velocity_rad_s=r.number("max_velocity_rad_s", positive=True),
        direction=direction,
        offset_rad=r.number("offset_rad", default=0.0),
        control=control,
        force_ratio=force_ratio,
    )
    r.no_extra()
    return joint


# A waypoint's value: a joint goes to a rad, or into a (low, high) range
# (staying put if already in it)
Waypoint = float | tuple[float, float]
Stage = tuple[str, ...] | dict[str, Waypoint]


def _pose_stages(data: dict, config: ArmConfig) -> dict[str, tuple[Stage, ...]]:
    """A pose's stages, one after the other: a list of joints moves them to the
    pose's values; a map {joint: rad} moves those joints to those values on
    the way (runner.pose_waypoints: skipped when the next list has nothing to
    do). A value [low, high] instead of a rad brings the joint into that
    range, the nearest end, and leaves it where it is when already in it."""
    out = {}
    names = config.joint_names
    for pose, groups in data.items():
        where = f"pose_stages.{pose}"
        if pose not in config.poses:
            raise ConfigError(f"{where}: no such pose (poses: {sorted(config.poses)})")
        if not isinstance(groups, list) or not all(
            (isinstance(g, list) and g and all(isinstance(n, str) for n in g))
            or (isinstance(g, dict) and g and all(isinstance(n, str) for n in g))
            for g in groups
        ):
            raise ConfigError(
                f"{where}: must be a list of joint lists or {{joint: rad}} maps, "
                "e.g. [{joint2: -0.6}, [joint4], [joint2, joint3]]"
            )
        listed = [n for g in groups if isinstance(g, list) for n in g]
        # Exactly the joints the pose sets (a gripper left out of the pose stays out)
        pose_joints = [n for n in names if n in config.poses[pose]]
        unknown = sorted(set(listed) - set(pose_joints))
        twice = sorted({n for n in listed if listed.count(n) > 1})
        missing = [n for n in pose_joints if n not in listed]
        if unknown or twice or missing:
            raise ConfigError(
                f"{where}: every joint of the pose once in a list (joints: {pose_joints}); "
                f"unknown {unknown}, twice {twice}, missing {missing}"
            )
        final = {n: i for i, g in enumerate(groups) if isinstance(g, list) for n in g}
        stages: list[Stage] = []
        for i, g in enumerate(groups):
            if isinstance(g, list):
                stages.append(tuple(g))
                continue
            approach = {}
            for n, value in g.items():
                if n not in pose_joints:
                    raise ConfigError(f"{where}: unknown joint {n!r} (joints: {pose_joints})")
                if final[n] < i:
                    raise ConfigError(f"{where}: {n} in a waypoint after its list")
                values = value if isinstance(value, list) else [value]
                if len(values) not in (1, 2) or any(
                    isinstance(v, bool) or not isinstance(v, (int, float)) for v in values
                ):
                    raise ConfigError(
                        f"{where}: {n} must be a number or [low, high], got {value!r}"
                    )
                joint = config.joint(n)
                for v in values:
                    if not joint.lower_rad <= v <= joint.upper_rad:
                        raise ConfigError(
                            f"{where}: {n} = {v:g} rad is outside "
                            f"[{joint.lower_rad:g}, {joint.upper_rad:g}]"
                        )
                if len(values) == 2 and values[0] > values[1]:
                    raise ConfigError(f"{where}: {n} = {value!r}: low above high")
                approach[n] = (
                    (float(values[0]), float(values[1])) if len(values) == 2 else float(values[0])
                )
            stages.append(approach)
        out[str(pose)] = tuple(stages)
    return out


def _poses(data: dict, config: ArmConfig) -> dict[str, dict[str, float]]:
    poses = {}
    for pose, values in data.items():
        if not isinstance(values, dict):
            raise ConfigError(f"poses.{pose}: must map joint names to rad, got {values!r}")
        missing = [
            j.name for j in config.joints if j.name not in values and not j.optional_in_poses
        ]
        if missing:
            raise ConfigError(
                f"poses.{pose}: missing joints {missing} (a pose sets every joint "
                "but the force_pos ones, which keep their goals when left out)"
            )
        config.check_positions(values, f"poses.{pose}")
        poses[str(pose)] = {n: float(values[n]) for n in config.joint_names if n in values}
    return poses


class _Reader:
    """Reads keys from one YAML mapping and reports unknown ones."""

    def __init__(self, data: Any, where: str) -> None:
        if not isinstance(data, dict):
            raise ConfigError(f"{where}: expected a mapping, got {type(data).__name__}")
        self.data = data
        self.where = where
        self.used: set[str] = set()

    def get(self, key: str, default: Any = None) -> Any:
        self.used.add(key)
        return self.data.get(key, default)

    def require(self, key: str) -> Any:
        self.used.add(key)
        if key not in self.data or self.data[key] is None:
            raise ConfigError(f"{self.where}: missing {key}")
        return self.data[key]

    def text(self, key: str) -> str:
        value = self.require(key)
        if not isinstance(value, str) or not value:
            raise ConfigError(f"{self.where}: {key} must be a non-empty string, got {value!r}")
        return value

    def optional_str(self, key: str) -> str | None:
        value = self.get(key)
        if value is None:
            return None
        if not isinstance(value, str):
            raise ConfigError(f"{self.where}: {key} must be a string or null, got {value!r}")
        return value

    def choice(self, key: str, options: tuple[str, ...]) -> str:
        value = self.require(key)
        if value not in options:
            raise ConfigError(f"{self.where}: {key} must be one of {options}, got {value!r}")
        return value

    def number(
        self,
        key: str,
        default: float | None = None,
        positive: bool = False,
        nonnegative: bool = False,
    ) -> float:
        value = self.get(key, default) if default is not None else self.require(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ConfigError(f"{self.where}: {key} must be a number, got {value!r}")
        value = float(value)
        if not math.isfinite(value):
            raise ConfigError(f"{self.where}: {key} must be finite, got {value!r}")
        if positive and value <= 0:
            raise ConfigError(f"{self.where}: {key} must be > 0, got {value:g}")
        if nonnegative and value < 0:
            raise ConfigError(f"{self.where}: {key} must be >= 0, got {value:g}")
        return value

    def integer(self, key: str, positive: bool = False, nonnegative: bool = False) -> int:
        value = self.require(key)
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigError(f"{self.where}: {key} must be an integer, got {value!r}")
        if positive and value <= 0:
            raise ConfigError(f"{self.where}: {key} must be > 0, got {value}")
        if nonnegative and value < 0:
            raise ConfigError(f"{self.where}: {key} must be >= 0, got {value}")
        return value

    def items(self, key: str) -> list:
        value = self.require(key)
        if not isinstance(value, list) or not value:
            raise ConfigError(f"{self.where}: {key} must be a non-empty list")
        return value

    def optional_dict(self, key: str) -> dict:
        value = self.get(key)
        if value is None:
            return {}
        if not isinstance(value, dict):
            raise ConfigError(f"{self.where}: {key} must be a mapping, got {value!r}")
        return value

    def no_extra(self) -> None:
        extra = sorted(set(self.data) - self.used)
        if extra:
            raise ConfigError(f"{self.where}: unknown keys {extra}")
