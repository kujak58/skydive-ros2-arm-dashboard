"""In-memory motors for tests and ``--mock`` runs. No hardware, no motorbridge.

Position control: each motor moves toward its goal at the goal's speed limit
(an ideal position-velocity controller). A force_pos joint (the gripper) moves
the same way: there is no object to squeeze.

Tests can inject temperatures, faults, lost feedback and a fake clock.
"""

from __future__ import annotations

from dataclasses import dataclass
from time import monotonic
from typing import TYPE_CHECKING, Callable

from ..errors import BusError
from . import MotorReading

if TYPE_CHECKING:
    from ..config import ArmConfig


@dataclass
class MockMotor:
    position_rad: float = 0.0
    velocity_rad_s: float = 0.0
    goal_rad: float | None = None
    speed_rad_s: float = 0.0
    enabled: bool = False
    mode_ready: bool = False
    control: str = "position"
    torque_nm: float = 0.0
    temperature_c: float = 35.0
    fault: str | None = None
    answers: bool = True  # False: the motor stopped answering
    feedback_at: float | None = None


class MockBus:
    def __init__(
        self,
        config: ArmConfig,
        positions: dict[str, float] | None = None,
        clock: Callable[[], float] = monotonic,
    ) -> None:
        """``positions``: start positions as motor angles (default 0)."""
        self.config = config
        self.clock = clock
        self.motors = {j.name: MockMotor() for j in config.joints}
        # force_pos joints (the gripper) move like position ones: no object to squeeze
        self.force_pos = {j.name for j in config.joints if j.control == "force_pos"}
        for name, value in (positions or {}).items():
            self.motors[name].position_rad = value
        self.is_open = False
        self.sent: list[dict[str, tuple[float, float]]] = []
        self.fail_disable = False
        # Seconds from a request to its answer. 0: answered at the next poll.
        # On the real bus an answer comes a few ms later, usually after that
        # cycle's read, and is stamped with the time it arrived.
        self.answer_delay_s = 0.0
        self._last = clock()
        self._requested: list[tuple[str, float]] = []  # (motor, when asked)

    # Test helpers

    def set_temperature(self, name: str, celsius: float) -> None:
        self.motors[name].temperature_c = celsius

    def set_fault(self, name: str, fault: str) -> None:
        motor = self.motors[name]
        motor.fault = fault
        motor.enabled = False

    def silence(self, name: str) -> None:
        self.motors[name].answers = False

    # MotorBus

    def open(self) -> None:
        self.is_open = True
        self._last = self.clock()

    def close(self) -> None:
        self.is_open = False

    def prepare(self) -> None:
        self._require_open()
        for name, motor in self.motors.items():
            if motor.enabled:
                raise BusError("mock: mode change while enabled")
            motor.mode_ready = True
            motor.control = "force_pos" if name in self.force_pos else "position"

    def enable(self) -> None:
        self._require_open()
        self._advance()
        for name, motor in self.motors.items():
            if not motor.mode_ready:
                raise BusError(f"mock: {name} enabled before prepare()")
            if motor.fault is None:
                motor.enabled = True
                # Like the firmware: an enabled motor first holds where it is.
                motor.goal_rad = motor.position_rad
                motor.torque_nm = 0.0
            self._requested.append((name, self.clock()))

    def disable(self) -> None:
        self._require_open()
        self._advance()
        for name, motor in self.motors.items():
            motor.enabled = False
            motor.goal_rad = None
            motor.velocity_rad_s = 0.0
            motor.torque_nm = 0.0
            self._requested.append((name, self.clock()))
        if self.fail_disable:
            raise BusError("mock: disable failed")

    def request_feedback(self) -> None:
        self._require_open()
        self._requested.extend((name, self.clock()) for name in self.motors)

    def send_positions(self, goals: dict[str, tuple[float, float]]) -> None:
        self._require_open()
        self._advance()
        self.sent.append(dict(goals))
        for name, (position, speed) in goals.items():
            motor = self.motors[name]
            if motor.enabled:
                motor.goal_rad = position
                motor.speed_rad_s = speed
            self._requested.append((name, self.clock()))

    def poll(self) -> None:
        self._require_open()
        self._advance()
        now = self.clock()
        waiting = []
        for name, asked_at in self._requested:
            arrives = asked_at + self.answer_delay_s
            if arrives > now:
                waiting.append((name, asked_at))
                continue
            motor = self.motors[name]
            if motor.answers:
                stamp = now if self.answer_delay_s == 0 else arrives
                motor.feedback_at = max(motor.feedback_at or stamp, stamp)
        self._requested = waiting

    def read(self) -> dict[str, MotorReading | None]:
        self._require_open()
        now = self.clock()
        out: dict[str, MotorReading | None] = {}
        for name, m in self.motors.items():
            if m.feedback_at is None:
                out[name] = None
                continue
            out[name] = MotorReading(
                position_rad=m.position_rad,
                velocity_rad_s=m.velocity_rad_s,
                torque_nm=m.torque_nm,
                temperature_mos_c=m.temperature_c,
                temperature_rotor_c=m.temperature_c - 5.0,
                enabled=m.enabled,
                fault=m.fault,
                age_s=now - m.feedback_at,
            )
        return out

    def _require_open(self) -> None:
        if not self.is_open:
            raise BusError("mock bus is not open")

    def _advance(self) -> None:
        now = self.clock()
        dt = max(0.0, now - self._last)
        self._last = now
        for m in self.motors.values():
            if not m.enabled or m.goal_rad is None:
                m.velocity_rad_s = 0.0
                continue
            error = m.goal_rad - m.position_rad
            step = min(abs(error), m.speed_rad_s * dt)
            step = step if error >= 0 else -step
            m.position_rad += step
            m.velocity_rad_s = step / dt if dt > 0 else 0.0
