"""Motor backends. Everything vendor-specific stays below this package.

A backend works in motor angles (rad) and joint names; ``B601Arm`` converts
between motor angles and joint positions and does every safety check. To add
a motor family (e.g. RobStride for the RS arm), implement ``MotorBus`` and add
it to ``make_bus``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from ..config import ArmConfig


@dataclass(frozen=True)
class MotorReading:
    """The last feedback of one motor, in motor angles."""

    position_rad: float
    velocity_rad_s: float
    torque_nm: float
    temperature_mos_c: float
    temperature_rotor_c: float
    enabled: bool
    fault: str | None  # vendor fault name (e.g. "over_current"), None when healthy
    age_s: float  # time since this feedback arrived


class MotorBus(Protocol):
    def open(self) -> None:
        """Open the adapter and register the motors. Never moves anything."""

    def close(self) -> None: ...

    def prepare(self) -> None:
        """Put every motor in position-velocity control; a joint with
        ``control: force_pos`` in the YAML (the gripper) in position with a
        current limit. Torque must be off."""

    def enable(self) -> None: ...

    def disable(self) -> None:
        """Torque off every motor. Raise BusError if any call failed."""

    def request_feedback(self) -> None:
        """Ask every motor for feedback (needed while no goals are being sent)."""

    def send_positions(self, goals: dict[str, tuple[float, float]]) -> None:
        """Send ``{name: (motor angle rad, speed limit rad/s)}``. Each goal
        also makes the motor answer with feedback. force_pos joints get their
        YAML force_ratio as the current limit."""

    def poll(self) -> None:
        """Take in the feedback that has arrived."""

    def read(self) -> dict[str, MotorReading | None]:
        """Latest feedback per joint; None if a motor has never answered."""


def make_bus(config: ArmConfig) -> MotorBus:
    if config.backend == "damiao":
        from .damiao import DamiaoBus

        return DamiaoBus(config)
    raise ValueError(f"no backend {config.backend!r}")  # ArmConfig.load validates this
