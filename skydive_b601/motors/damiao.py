"""Damiao motors (B601-DM) through motorbridge (https://github.com/motorbridge/motorbridge).

Install with ``pip install "skydive-b601[damiao]"``. Only RAM state is
changed (control mode, enable); nothing is written to the motors' flash.

The arm joints run in POS_VEL; the gripper (``control: force_pos``) in
FORCE_POS, as Seeed's LeRobot plugin drives it: a goal angle, a speed limit
and a current limit, so closing on an object squeezes it with a bounded force.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from ..errors import BusError
from . import MotorReading

if TYPE_CHECKING:
    from ..config import ArmConfig

# Damiao feedback status (the ERR field of the feedback frame).
DISABLED = 0x0
ENABLED = 0x1
FAULTS = {
    0x8: "over_voltage",
    0x9: "under_voltage",
    0xA: "over_current",
    0xB: "mos_over_temperature",
    0xC: "rotor_over_temperature",
    0xD: "lost_communication",
    0xE: "overload",
}
MODE_TIMEOUT_MS = 1000
MODE_RETRIES = 10


class DamiaoBus:
    def __init__(self, config: ArmConfig) -> None:
        self._config = config
        self._controller = None
        self._motors: dict[str, object] = {}
        # force_pos joints (the gripper): name -> current limit ratio
        self._force_ratio = {
            j.name: j.force_ratio for j in config.joints if j.control == "force_pos"
        }

    def open(self) -> None:
        try:
            import motorbridge
        except ImportError as exc:
            raise BusError(
                f'the damiao backend needs motorbridge: pip install "skydive-b601[damiao]" ({exc})'
            ) from exc
        self._mb = motorbridge
        c = self._config
        if not c.port:
            raise BusError(
                "no port: give --port (dm_serial: /dev/serial/by-id/..., socketcan: can0)"
            )
        try:
            if c.interface == "dm_serial":
                self._controller = motorbridge.Controller.from_dm_serial(c.port, c.baud)
            else:
                self._controller = motorbridge.Controller(c.port)
            for j in c.joints:
                self._motors[j.name] = self._controller.add_damiao_motor(
                    j.motor_id, j.feedback_id, j.model
                )
        except motorbridge.MotorBridgeError as exc:
            self.close()
            raise BusError(f"cannot open {c.interface} {c.port}: {exc}") from exc

    def close(self) -> None:
        for motor in self._motors.values():
            try:
                motor.close()
            except Exception:  # noqa: BLE001 - closing best effort
                pass
        self._motors = {}
        if self._controller is not None:
            try:
                self._controller.close()
            finally:
                self._controller = None

    def prepare(self) -> None:
        for name, motor in self._motors.items():
            if name in self._force_ratio:
                mode = self._mb.Mode.FORCE_POS
            else:
                mode = self._mb.Mode.POS_VEL
            # Retried like Seeed's LeRobot plugin does; the first try can time out.
            for attempt in range(MODE_RETRIES):
                try:
                    motor.ensure_mode(mode, MODE_TIMEOUT_MS)
                    break
                except self._mb.MotorBridgeError as exc:
                    if attempt == MODE_RETRIES - 1:
                        raise BusError(f"{name}: cannot set its control mode: {exc}") from exc

    def enable(self) -> None:
        self._call("enable", lambda m: m.enable())

    def disable(self) -> None:
        self._call("disable", lambda m: m.disable())

    def request_feedback(self) -> None:
        self._call("request feedback", lambda m: m.request_feedback())

    def send_positions(self, goals: dict[str, tuple[float, float]]) -> None:
        motors = self._motors
        try:
            for name, (position, speed) in goals.items():
                ratio = self._force_ratio.get(name)
                if ratio is None:
                    motors[name].send_pos_vel(position, speed)
                else:
                    motors[name].send_force_pos(position, speed, ratio)
        except self._mb.MotorBridgeError as exc:
            raise BusError(f"send position: {exc}") from exc

    def poll(self) -> None:
        try:
            self._controller.poll_feedback_once()
        except self._mb.MotorBridgeError as exc:
            raise BusError(f"poll feedback: {exc}") from exc

    def read(self) -> dict[str, MotorReading | None]:
        out: dict[str, MotorReading | None] = {}
        for name, motor in self._motors.items():
            try:
                snap = motor.get_state_snapshot()
            except self._mb.MotorBridgeError as exc:
                raise BusError(f"{name}: read state: {exc}") from exc
            if snap is None:
                out[name] = None
                continue
            s = snap.state
            # motorbridge decodes the ERR field (0 disabled, 1 enabled, 8-14
            # faults). Anything else, e.g. a raw byte, reads as a fault: safe side.
            status = s.status_code
            out[name] = MotorReading(
                position_rad=s.pos,
                velocity_rad_s=s.vel,
                torque_nm=s.torq,
                temperature_mos_c=s.t_mos,
                temperature_rotor_c=s.t_rotor,
                enabled=status == ENABLED,
                fault=None
                if status in (DISABLED, ENABLED)
                else FAULTS.get(status, f"status 0x{status:X}"),
                age_s=snap.feedback_age_s,
            )
        return out

    def _call(self, what: str, operation) -> None:
        """Run ``operation`` on every motor, even after one fails; then raise."""
        errors = []
        for name, motor in self._motors.items():
            try:
                operation(motor)
            except self._mb.MotorBridgeError as exc:
                errors.append(f"{name}: {exc}")
        if errors:
            raise BusError(f"{what} failed: {'; '.join(errors)}")
