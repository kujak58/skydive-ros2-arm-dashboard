"""``B601Arm``: bus access and every safety check, in joint coordinates (rad).

- ``connect()`` never moves anything and never changes motor settings.
- ``enable_torque()`` puts the motors in position-velocity control (the
  gripper, ``control: force_pos``, in position with a current limit) and,
  right after torque on, sends the measured position as the goal.
- ``set_positions()`` never reads: one goal per motor. Each goal also makes the
  motor send feedback, which the next ``read_state()`` takes in.
- On any detected fault: torque off on every joint, ``FaultError``, latched
  until ``disconnect()`` / ``connect()``.

Torque off makes the arm fall under its own weight. Move it to a resting pose
before ``disable_torque()``; a fault cannot do that.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from time import monotonic

from .config import ArmConfig
from .errors import BusError, CommandError, FaultError, StateError
from .motors import MotorBus, MotorReading, make_bus

CONNECT_TIMEOUT_S = 1.0
CONNECT_POLL_S = 0.01
# Goals are sent with speed limits that bring every position-controlled joint
# to its goal at the same time (the one that needs longest at its
# max_velocity_rad_s): a light wrist does not race ahead of a loaded shoulder.
# No joint's limit goes below this.
SYNC_MIN_VELOCITY_RAD_S = 0.05
# How far past feedback_timeout_s the times of requests are kept
ASKED_HORIZON_S = 0.5


@dataclass(frozen=True)
class JointState:
    position_rad: float
    velocity_rad_s: float
    torque_nm: float
    temperature_c: float  # the hotter of the driver (MOS) and the winding (rotor)
    enabled: bool


@dataclass(frozen=True)
class ArmState:
    timestamp_s: float  # time.monotonic() when the feedback was taken in
    joints: dict[str, JointState]
    warnings: tuple[str, ...] = ()  # e.g. temperatures above temperature_warn_c

    @property
    def positions(self) -> dict[str, float]:
        return {name: j.position_rad for name, j in self.joints.items()}


class B601Arm:
    def __init__(
        self,
        config: ArmConfig,
        bus: MotorBus | None = None,
        clock: Callable[[], float] = monotonic,
    ) -> None:
        self._config = config
        self._bus = bus if bus is not None else make_bus(config)
        self._clock = clock
        self._lock = threading.RLock()
        self._joints = {j.name: j for j in config.joints}
        self._connected = False
        self._armed = False
        self._armed_at = 0.0
        self._goal: dict[str, float] | None = None
        self._measured: dict[str, float] = {}  # joint positions of the last read
        self._monitor: dict[str, tuple[float, float]] = {}
        self._sent = False
        # When feedback was asked for (a request or a goal), oldest first: a
        # motor's silence counts from the first time it was asked after its
        # latest feedback, so a pause of our own loop is not the motor's fault.
        self._asked: deque[float] = deque()
        self._fault: str | None = None
        self._stop_sent: bool | None = None

    # Properties

    @property
    def config(self) -> ArmConfig:
        return self._config

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._config.joint_names

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def faulted(self) -> bool:
        return self._fault is not None

    @property
    def fault(self) -> str | None:
        return self._fault

    @property
    def stop_sent(self) -> bool | None:
        """After a fault: True if torque off was accepted for every motor,
        False if it failed (cut the power). None without a fault."""
        return self._stop_sent

    @property
    def goal(self) -> dict[str, float] | None:
        """The goal being held (joint rad), None while torque is off."""
        with self._lock:
            return None if self._goal is None else dict(self._goal)

    def __enter__(self) -> B601Arm:
        self.connect()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.disconnect()

    # Connection

    def connect(self) -> None:
        """Open the bus and wait until every motor answers. Moves nothing."""
        with self._lock:
            if self._connected:
                return
            self._fault = None
            self._stop_sent = None
            self._sent = False
            self._asked.clear()
            self._bus.open()
            self._connected = True
            try:
                readings = self._wait_for_feedback()
                enabled = [name for name, r in readings.items() if r.enabled]
                if enabled:
                    raise StateError(
                        f"{', '.join(enabled)}: torque is already on (another program may be "
                        "driving the arm). Stop it, or power-cycle the arm"
                    )
                self._check(readings)
            except BaseException:
                self._connected = False
                self._bus.close()
                raise

    def disconnect(self) -> None:
        """Torque off (the arm falls) and close the bus."""
        with self._lock:
            if not self._connected:
                return
            try:
                if self._armed and self._fault is None:
                    self._bus.disable()
            finally:
                self._armed = False
                self._goal = None
                self._connected = False
                self._bus.close()

    def _wait_for_feedback(self) -> dict[str, MotorReading]:
        deadline = monotonic() + CONNECT_TIMEOUT_S
        while True:
            self._note_asked()
            self._bus.request_feedback()
            self._bus.poll()
            readings = self._bus.read()
            missing = [name for name in self.joint_names if readings.get(name) is None]
            if not missing:
                return readings  # type: ignore[return-value]
            if monotonic() > deadline:
                ids = ", ".join(
                    f"{n} (motor 0x{self._joints[n].motor_id:02X}, "
                    f"feedback 0x{self._joints[n].feedback_id:02X})"
                    for n in missing
                )
                raise BusError(
                    f"no answer within {CONNECT_TIMEOUT_S:g} s from {ids}: check the power, "
                    "the CAN wiring and the IDs in the YAML"
                )
            time.sleep(CONNECT_POLL_S)

    # Torque

    def enable_torque(self) -> None:
        """Arm at the measured position: nothing moves.

        A joint that starts outside its limits is accepted; it is monitored
        against the limits widened to its start, which narrow back as it moves in.
        """
        with self._lock:
            self._require_healthy()
            if self._armed:
                return
            held = self._start_monitor()
            with self._guarded():
                self._bus.prepare()
                self._bus.enable()
                self._goal = held
                self._send()
                self._armed = True
                self._armed_at = self._clock()

    def _start_monitor(self) -> dict[str, float]:
        """Read the pose torque goes on at and widen the monitored limits to it."""
        state = self._read_checked(request=True)
        held = state.positions
        margin = self._config.limit_margin_rad
        self._monitor = {
            name: (min(j.lower_rad, held[name]) - margin, max(j.upper_rad, held[name]) + margin)
            for name, j in self._joints.items()
        }
        return held

    def disable_torque(self) -> None:
        """Torque off every joint. The arm falls: move it to rest first."""
        with self._lock:
            self._require_connected()
            if self._fault is not None:
                return
            with self._guarded():
                self._armed = False
                self._goal = None
                self._sent = False
                self._bus.disable()

    def set_zero(self, name: str) -> tuple[float, float]:
        """Make joint ``name`` read 0 where it is now, by setting its
        offset_rad to the motor angle here. Nothing is sent to the motor (a
        Damiao zero does not survive a power cycle); keep the offset yourself
        (with_offsets) to have it after a restart. Torque must be off.
        Returns the joint position just before and the new offset_rad."""
        with self._lock:
            self._require_healthy()
            if self._armed:
                raise StateError("torque is on: turn it off before setting a zero")
            joint = self._joints.get(name)
            if joint is None:
                raise CommandError(f"unknown joint {name!r} (joints: {list(self.joint_names)})")
            before = self._read_checked(request=True).joints[name].position_rad
            offset = joint.to_motor(before)  # the motor angle here
            self._config = self._config.with_offsets({name: offset})
            self._joints = {j.name: j for j in self._config.joints}
            self._read_checked(request=True)
            return before, offset

    # Commands

    def check_command(self, positions: Mapping[str, float]) -> dict[str, float]:
        """Validate a (partial) command; return it as floats. Raises CommandError.

        A value must lie within the joint's limits, except that a joint held
        outside its limits (it started there) may be commanded anywhere
        between its held goal and the limits, so it can be brought back in.
        """
        if not positions:
            raise CommandError("empty command")
        with self._lock:
            held = self._goal or {}
        out = {}
        for name, value in positions.items():
            joint = self._joints.get(name)
            if joint is None:
                raise CommandError(f"unknown joint {name!r} (joints: {list(self.joint_names)})")
            try:
                value = float(value)
            except (TypeError, ValueError):
                raise CommandError(f"{name}: {value!r} is not a number") from None
            if not math.isfinite(value):
                raise CommandError(f"{name}: {value} is not finite")
            low, high = joint.lower_rad, joint.upper_rad
            if name in held:
                low, high = min(low, held[name]), max(high, held[name])
            if not low <= value <= high:
                raise CommandError(
                    f"{name}: {value:.4f} rad is outside [{joint.lower_rad:g}, {joint.upper_rad:g}]"
                )
            out[name] = value
        return out

    def set_positions(self, positions: Mapping[str, float]) -> None:
        """Send goals (joint rad). Joints left out keep their goals."""
        with self._lock:
            self._require_healthy()
            if not self._armed or self._goal is None:
                raise StateError("torque is off: enable_torque() first")
            command = self.check_command(positions)
            self._goal = {**self._goal, **command}
            with self._guarded():
                self._send()

    def hold(self) -> None:
        """Send the held goal again: keeps the motors answering every cycle."""
        with self._lock:
            self._require_healthy()
            if self._armed:
                with self._guarded():
                    self._send()

    def _send(self) -> None:
        limits = self._velocity_limits()
        goals = {
            name: (j.to_motor(self._goal[name]), limits[name]) for name, j in self._joints.items()
        }
        self._note_asked()
        self._bus.send_positions(goals)
        self._sent = True

    # State

    def _velocity_limits(self) -> dict[str, float]:
        """Each joint's speed limit for the goals now: position-controlled
        joints scaled to arrive together (SYNC_MIN_VELOCITY_RAD_S at least);
        force_pos joints (the gripper) at their max_velocity_rad_s."""
        limits = {name: j.max_velocity_rad_s for name, j in self._joints.items()}
        synced = [
            n for n, j in self._joints.items() if j.control != "force_pos" and n in self._measured
        ]
        errors = {n: abs(self._goal[n] - self._measured[n]) for n in synced}
        needed = max((errors[n] / limits[n] for n in synced), default=0.0)
        if needed > 0:
            for n in synced:
                limits[n] = min(limits[n], max(SYNC_MIN_VELOCITY_RAD_S, errors[n] / needed))
        return limits

    def read_state(self) -> ArmState:
        """Take in the motors' feedback and check it.

        Asks for feedback only if no goal was sent since the last read.
        """
        with self._lock:
            self._require_healthy()
            return self._read_checked(request=not self._sent)

    def _read_checked(self, request: bool) -> ArmState:
        with self._guarded():
            if request:
                self._note_asked()
                self._bus.request_feedback()
            self._bus.poll()
            readings = self._bus.read()
            self._sent = False
        warnings = self._check(readings)
        joints = {}
        for name, j in self._joints.items():
            r = readings[name]
            joints[name] = JointState(
                position_rad=j.from_motor(r.position_rad),
                velocity_rad_s=j.direction * r.velocity_rad_s,
                torque_nm=j.direction * r.torque_nm,
                temperature_c=max(r.temperature_mos_c, r.temperature_rotor_c),
                enabled=r.enabled,
            )
        self._measured = {name: s.position_rad for name, s in joints.items()}
        return ArmState(self._clock(), joints, tuple(warnings))

    def _check(self, readings: Mapping[str, MotorReading | None]) -> list[str]:
        """Fault on anything unsafe; return warnings."""
        c = self._config
        warnings = []
        now = self._clock()
        settled = self._armed and now - self._armed_at > c.feedback_timeout_s
        for name, j in self._joints.items():
            r = readings.get(name)
            if r is None:
                self._trip(f"{name}: no feedback from motor 0x{j.motor_id:02X}")
            silent = self._unanswered_s(now, r.age_s)
            if silent > c.feedback_timeout_s:
                self._trip(
                    f"{name}: no feedback for {silent:.3f} s while asked "
                    f"(feedback_timeout_s {c.feedback_timeout_s:g})"
                )
            if r.fault is not None:
                self._trip(f"{name}: motor reports {r.fault}")
            temperature = max(r.temperature_mos_c, r.temperature_rotor_c)
            if temperature >= c.temperature_limit_c:
                self._trip(
                    f"{name}: temperature {temperature:.0f} C reached temperature_limit_c "
                    f"{c.temperature_limit_c:g}"
                )
            if temperature >= c.temperature_warn_c:
                warnings.append(f"{name}: temperature {temperature:.0f} C")
            if settled and not r.enabled:
                self._trip(f"{name}: motor turned its torque off by itself")
            if self._armed:
                position = j.from_motor(r.position_rad)
                low, high = self._monitor[name]
                # The monitored interval narrows back to the limits as the joint moves in.
                # Never inside the held goal: a joint brought back by hand or
                # overshooting may still return to a goal outside the limits.
                goal = self._goal[name] if self._goal else position
                low = max(low, min(j.lower_rad, position, goal) - c.limit_margin_rad)
                high = min(high, max(j.upper_rad, position, goal) + c.limit_margin_rad)
                self._monitor[name] = (low, high)
                if not low <= position <= high:
                    self._trip(
                        f"{name}: measured {position:.4f} rad is outside "
                        f"[{j.lower_rad:g}, {j.upper_rad:g}] by more than "
                        f"limit_margin_rad {c.limit_margin_rad:g}"
                    )
        return warnings

    # Faults

    def _note_asked(self) -> None:
        now = self._clock()
        self._asked.append(now)
        # Older entries cannot change a verdict: by then the timeout has passed.
        horizon = now - self._config.feedback_timeout_s - ASKED_HORIZON_S
        while self._asked and self._asked[0] < horizon:
            self._asked.popleft()

    def _unanswered_s(self, now: float, age_s: float) -> float:
        """How long a motor whose latest feedback is ``age_s`` old has left
        requests unanswered: since the first request after that feedback.

        Answers arrive a few ms after a request, often after this cycle's read,
        so a single stale read is normal; and when our own loop pauses (the
        process was busy) nobody asked, so that time does not count.
        """
        answered_at = now - age_s
        for asked_at in self._asked:
            if asked_at > answered_at:
                return now - asked_at
        return 0.0

    def emergency_stop(self, reason: str) -> None:
        """Torque off every joint and latch ``reason`` as a fault (no raise)."""
        with self._lock:
            if not self._connected or self._fault is not None:
                return
            try:
                self._trip(reason)
            except FaultError:
                pass

    def _trip(self, message: str) -> None:
        """Torque off everything, latch and raise."""
        self._fault = message
        self._armed = False
        self._goal = None
        self._sent = False
        try:
            self._bus.disable()
            self._stop_sent = True
        except Exception as exc:  # noqa: BLE001 - must not hide the fault
            self._stop_sent = False
            message += f"; torque off failed ({exc}): cut the power"
            self._fault = message
        raise FaultError(message)

    def _guarded(self):
        return _Guard(self)

    def _require_connected(self) -> None:
        if not self._connected:
            raise StateError("not connected: connect() first")

    def _require_healthy(self) -> None:
        self._require_connected()
        if self._fault is not None:
            raise FaultError(f"fault latched: {self._fault}. disconnect() and connect() again")


class _Guard:
    """Turn bus errors into a latched fault."""

    def __init__(self, arm: B601Arm) -> None:
        self._arm = arm

    def __enter__(self) -> None:
        return None

    def __exit__(self, exc_type, exc, tb) -> bool:
        if isinstance(exc, BusError):
            self._arm._trip(f"bus error: {exc}")  # raises FaultError from here
        return False
