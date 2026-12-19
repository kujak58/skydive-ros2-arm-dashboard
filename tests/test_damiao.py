"""DamiaoBus against a fake motorbridge module: the calls it makes and how it
reads feedback. (The real library needs an adapter.)"""

import sys
import types
from dataclasses import dataclass

import pytest

from skydive_b601 import B601Arm, BusError, FaultError
from skydive_b601.motors.damiao import DamiaoBus


class MotorBridgeError(RuntimeError):
    pass


@dataclass
class State:
    pos: float = 0.0
    vel: float = 0.0
    torq: float = 0.0
    t_mos: float = 30.0
    t_rotor: float = 28.0
    status_code: int = 0


@dataclass
class Snapshot:
    state: State
    feedback_age_s: float


class FakeMotor:
    def __init__(self, log, motor_id):
        self.log, self.id = log, motor_id
        self.state = State()
        self.answered = False

    def _record(self, *call):
        self.log.append((self.id, *call))

    def ensure_mode(self, mode, timeout_ms):
        self._record("ensure_mode", mode)

    def enable(self):
        self._record("enable")
        self.state.status_code = 1

    def disable(self):
        self._record("disable")
        self.state.status_code = 0

    def request_feedback(self):
        self.answered = True

    def send_pos_vel(self, pos, vlim):
        self._record("send_pos_vel", round(pos, 6), vlim)
        self.answered = True

    def send_force_pos(self, pos, vlim, ratio):
        self._record("send_force_pos", round(pos, 6), vlim, ratio)
        self.answered = True

    def get_state_snapshot(self):
        return Snapshot(self.state, 0.001) if self.answered else None

    def close(self):
        pass


class FakeController:
    def __init__(self, channel):
        self.log = []
        self.channel = channel
        self.motors = {}

    @classmethod
    def from_dm_serial(cls, serial_port, baud):
        return cls(f"dm_serial:{serial_port}@{baud}")

    def add_damiao_motor(self, motor_id, feedback_id, model):
        motor = FakeMotor(self.log, motor_id)
        self.motors[motor_id] = motor
        return motor

    def poll_feedback_once(self):
        pass

    def close(self):
        pass


@pytest.fixture
def fake_motorbridge(monkeypatch):
    module = types.ModuleType("motorbridge")
    module.Controller = FakeController
    module.Mode = types.SimpleNamespace(POS_VEL=2, FORCE_POS=3)
    module.MotorBridgeError = MotorBridgeError
    monkeypatch.setitem(sys.modules, "motorbridge", module)
    return module


def test_open_uses_the_dm_serial_bridge(config, fake_motorbridge):
    bus = DamiaoBus(config)
    bus.open()
    assert bus._controller.channel == "dm_serial:mock@921600"
    assert sorted(bus._controller.motors) == [1, 2, 3, 4, 5, 6, 7]


def test_enable_sequence_and_goals(config, fake_motorbridge):
    bus = DamiaoBus(config)
    arm = B601Arm(config, bus=bus)
    arm.connect()
    arm.enable_torque()
    log = bus._controller.log
    calls = [c[1] for c in log]
    # Mode first (torque off), then enable, then the measured pose as the goal.
    assert calls.index("ensure_mode") < calls.index("enable") < calls.index("send_pos_vel")
    assert (1, "send_pos_vel", 0.0, 2.0) in log
    assert (4, "send_pos_vel", 0.0, 3.0) in log
    arm.disconnect()
    assert (1, "disable") in log
    assert (7, "disable") in log


def test_gripper_runs_in_force_pos(config, fake_motorbridge):
    bus = DamiaoBus(config)
    arm = B601Arm(config, bus=bus)
    arm.connect()
    arm.enable_torque()
    log = bus._controller.log
    assert (1, "ensure_mode", 2) in log  # Mode.POS_VEL
    assert (7, "ensure_mode", 3) in log  # Mode.FORCE_POS
    arm.set_positions({"gripper": 2.0})  # open: the motor turns negative
    assert (7, "send_force_pos", -2.0, 2.5, 0.1) in log
    assert not any(c[0] == 7 and c[1] == "send_pos_vel" for c in log)
    arm.disconnect()


def test_feedback_fields(config, fake_motorbridge):
    bus = DamiaoBus(config)
    bus.open()
    motor = bus._controller.motors[2]
    motor.state = State(pos=-0.5, vel=0.1, torq=1.5, t_mos=40.0, t_rotor=45.0, status_code=1)
    bus.request_feedback()
    reading = bus.read()["joint2"]
    assert reading.position_rad == -0.5
    assert reading.temperature_rotor_c == 45.0
    assert reading.enabled and reading.fault is None


@pytest.mark.parametrize(
    "code, fault",
    [
        (0x8, "over_voltage"),
        (0xA, "over_current"),
        (0xD, "lost_communication"),
        (0x5, "status 0x5"),
    ],
)
def test_status_codes(config, fake_motorbridge, code, fault):
    bus = DamiaoBus(config)
    bus.open()
    bus._controller.motors[3].state.status_code = code
    bus.request_feedback()
    reading = bus.read()["joint3"]
    assert reading.fault == fault and not reading.enabled


def test_motor_fault_trips_the_arm(config, fake_motorbridge):
    bus = DamiaoBus(config)
    arm = B601Arm(config, bus=bus)
    arm.connect()
    arm.enable_torque()
    bus._controller.motors[5].state.status_code = 0xB
    arm.hold()
    with pytest.raises(FaultError, match="joint5: motor reports mos_over_temperature"):
        arm.read_state()
    arm.disconnect()


def test_errors_become_bus_errors(config, fake_motorbridge):
    bus = DamiaoBus(config)
    bus.open()

    def broken(*args):
        raise MotorBridgeError("frame lost")

    bus._motors["joint6"].disable = broken
    with pytest.raises(BusError, match="disable failed: joint6: frame lost"):
        bus.disable()
    # The other motors were still told to turn torque off.
    assert (1, "disable") in bus._controller.log


def test_missing_motorbridge_says_how_to_install(config, monkeypatch):
    monkeypatch.setitem(sys.modules, "motorbridge", None)
    with pytest.raises(BusError, match=r'pip install "skydive-b601\[damiao\]"'):
        DamiaoBus(config).open()
