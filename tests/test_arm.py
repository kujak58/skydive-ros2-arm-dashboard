import pytest

from skydive_b601 import B601Arm, BusError, CommandError, FaultError, StateError
from skydive_b601.motors.mock import MockBus


def test_connect_moves_nothing_and_reads_state(make_arm):
    arm, bus = make_arm(positions={"joint2": -0.5})
    state = arm.read_state()
    assert state.positions["joint2"] == pytest.approx(-0.5)
    assert not arm.armed
    assert bus.sent == []
    assert not any(m.enabled for m in bus.motors.values())


def test_connect_fails_when_a_motor_does_not_answer(config, clock):
    bus = MockBus(config, clock=clock)
    bus.silence("joint5")
    with pytest.raises(BusError, match=r"joint5 \(motor 0x05, feedback 0x15\)"):
        B601Arm(config, bus=bus, clock=clock).connect()
    assert not bus.is_open


def test_connect_refuses_motors_already_enabled(config, clock):
    bus = MockBus(config, clock=clock)
    bus.open()
    bus.prepare()
    bus.enable()
    bus.close()
    with pytest.raises(StateError, match="torque is already on"):
        B601Arm(config, bus=bus, clock=clock).connect()


def test_enable_holds_the_measured_pose(make_arm, clock):
    start = {"joint1": 0.3, "joint3": -1.0}
    arm, bus = make_arm(positions=start)
    arm.enable_torque()
    assert arm.armed
    goals = bus.sent[-1]
    assert goals["joint1"] == (pytest.approx(0.3), 2.0)
    assert goals["joint3"] == (pytest.approx(-1.0), 2.0)
    clock.advance(0.5)
    state = arm.read_state()
    assert state.positions["joint1"] == pytest.approx(0.3)


def test_set_positions_moves_at_the_speed_limit(make_arm, clock):
    arm, bus = make_arm()
    arm.enable_torque()
    arm.set_positions({"joint1": 1.0})
    clock.advance(0.1)
    arm.hold()
    state = arm.read_state()
    assert state.positions["joint1"] == pytest.approx(0.2)  # 2 rad/s * 0.1 s
    assert arm.goal["joint2"] == 0.0  # partial command keeps the others


@pytest.mark.parametrize(
    "command, message",
    [
        ({}, "empty command"),
        ({"wrist": 0.0}, "unknown joint 'wrist'"),
        ({"joint1": float("nan")}, "joint1: nan is not finite"),
        ({"joint1": "a"}, "joint1: 'a' is not a number"),
        ({"joint2": 0.2}, "joint2: 0.2000 rad is outside [-2.9671, 0]"),
    ],
)
def test_bad_commands_are_rejected_not_clamped(make_arm, command, message):
    arm, bus = make_arm()
    arm.enable_torque()
    sent = len(bus.sent)
    with pytest.raises(CommandError) as info:
        arm.set_positions(command)
    assert message in str(info.value)
    assert len(bus.sent) == sent


def test_commands_need_torque(make_arm):
    arm, _ = make_arm()
    with pytest.raises(StateError, match="torque is off"):
        arm.set_positions({"joint1": 0.1})


def test_joint_starting_outside_limits_can_come_back(make_arm, clock):
    arm, _ = make_arm(positions={"joint2": 0.15})  # above upper 0, inside the margin+start
    arm.enable_torque()
    arm.set_positions({"joint2": 0.1})  # toward the limit: allowed
    with pytest.raises(CommandError):
        arm.set_positions({"joint2": 0.2})  # farther out: rejected
    arm.set_positions({"joint2": -0.5})
    clock.advance(0.5)
    arm.hold()
    arm.read_state()
    with pytest.raises(CommandError):
        arm.set_positions({"joint2": 0.05})  # back inside: normal limits again


@pytest.mark.parametrize(
    "inject, message",
    [
        (lambda bus: bus.set_temperature("joint4", 101), "joint4: temperature 101 C reached"),
        (lambda bus: bus.set_fault("joint2", "over_current"), "joint2: motor reports over_current"),
    ],
)
def test_faults_turn_torque_off_and_latch(make_arm, clock, inject, message):
    arm, bus = make_arm()
    arm.enable_torque()
    inject(bus)
    with pytest.raises(FaultError, match=message):
        arm.read_state()
    assert not arm.armed
    assert arm.stop_sent is True
    assert not any(m.enabled for m in bus.motors.values())
    with pytest.raises(FaultError, match="fault latched"):
        arm.set_positions({"joint1": 0.1})
    arm.disconnect()
    for motor in bus.motors.values():
        motor.fault, motor.temperature_c = None, 35.0
    arm.connect()
    assert not arm.faulted


def test_lost_feedback_is_a_fault(make_arm, clock):
    arm, bus = make_arm()
    arm.enable_torque()
    bus.silence("joint6")
    clock.advance(0.05)
    arm.hold()
    arm.read_state()
    clock.advance(0.06)
    arm.hold()
    # Asked at 0.05 s and 0.11 s, unanswered: silent for 0.06 s so far
    arm.read_state()
    clock.advance(0.05)
    arm.hold()
    with pytest.raises(FaultError, match="joint6: no feedback for 0.110 s while asked"):
        arm.read_state()


def read_every(arm, clock, seconds, period=0.01):
    for _ in range(round(seconds / period)):
        clock.advance(period)
        arm.read_state()


def test_a_pause_of_our_own_loop_is_not_lost_feedback(make_arm, clock):
    """The arm faulted 0.23 s after start with torque off ("joint1: no feedback
    for 0.163 s"): the process paused, nobody asked, and the answer to the
    first request after the pause comes after that cycle's read."""
    arm, bus = make_arm()
    bus.answer_delay_s = 0.003
    read_every(arm, clock, 0.05)
    clock.advance(0.163)  # our loop did not run
    arm.read_state()  # every reading is 0.17 s old: asked only now
    read_every(arm, clock, 0.05)
    assert not arm.faulted
    arm.enable_torque()
    clock.advance(0.2)
    arm.hold()
    arm.read_state()
    read_every(arm, clock, 0.05)
    assert arm.armed and not arm.faulted


def test_a_silent_motor_still_faults_when_answers_come_late(make_arm, clock):
    arm, bus = make_arm()
    bus.answer_delay_s = 0.003
    read_every(arm, clock, 0.05)
    bus.silence("joint3")
    read_every(arm, clock, 0.08)  # asked every 10 ms for 0.08 s, no answer
    assert not arm.faulted
    with pytest.raises(FaultError, match=r"joint3: no feedback for 0\.1\d\d s while asked"):
        read_every(arm, clock, 0.05)


def test_motor_dropping_torque_is_a_fault(make_arm, clock):
    arm, bus = make_arm()
    arm.enable_torque()
    clock.advance(0.2)
    bus.motors["joint3"].enabled = False
    arm.hold()
    with pytest.raises(FaultError, match="joint3: motor turned its torque off"):
        arm.read_state()


def test_position_beyond_limits_is_a_fault(make_arm, clock):
    arm, bus = make_arm()
    arm.enable_torque()
    bus.motors["joint5"].position_rad = 1.8  # pushed past 1.5708 + 0.1
    bus.motors["joint5"].goal_rad = 1.8
    arm.hold()
    with pytest.raises(FaultError, match="joint5: measured 1.8000 rad is outside"):
        arm.read_state()


def test_temperature_warning(make_arm):
    arm, bus = make_arm()
    bus.set_temperature("joint1", 85)
    assert arm.read_state().warnings == ("joint1: temperature 85 C",)


def test_failed_torque_off_says_cut_the_power(make_arm):
    arm, bus = make_arm()
    arm.enable_torque()
    bus.fail_disable = True
    bus.set_temperature("joint1", 120)
    with pytest.raises(FaultError, match="cut the power"):
        arm.read_state()
    assert arm.stop_sent is False


def test_bus_error_while_sending_is_a_fault(make_arm, monkeypatch):
    arm, bus = make_arm()
    arm.enable_torque()

    def broken(goals):
        raise BusError("adapter unplugged")

    monkeypatch.setattr(bus, "send_positions", broken)
    with pytest.raises(FaultError, match="bus error: adapter unplugged"):
        arm.set_positions({"joint1": 0.1})


def test_direction_and_offset(config, clock):
    joints = list(config.joints)
    joints[0] = type(joints[0])(**{**joints[0].__dict__, "direction": -1, "offset_rad": 0.5})
    cfg = type(config)(**{**config.__dict__, "joints": tuple(joints)})
    bus = MockBus(cfg, positions={"joint1": 0.5}, clock=clock)  # motor 0.5 = joint 0
    arm = B601Arm(cfg, bus=bus, clock=clock)
    arm.connect()
    assert arm.read_state().positions["joint1"] == pytest.approx(0.0)
    arm.enable_torque()
    arm.set_positions({"joint1": 0.2})
    assert bus.sent[-1]["joint1"][0] == pytest.approx(0.3)
    arm.disconnect()


def test_monitor_never_narrows_inside_the_held_goal(make_arm, clock):
    arm, bus = make_arm(positions={"joint2": 0.15})  # held above upper 0
    arm.enable_torque()
    bus.motors["joint2"].position_rad = -0.2  # pushed in by hand
    arm.hold()
    arm.read_state()
    bus.motors["joint2"].position_rad = 0.15  # back at its legal held goal
    arm.hold()
    arm.read_state()  # no fault


def test_read_after_disable_asks_for_feedback(make_arm, clock):
    arm, bus = make_arm()
    arm.enable_torque()
    arm.set_positions({"joint1": 0.1})
    arm.disable_torque()
    clock.advance(1.0)
    arm.read_state()  # would see 1 s old feedback if it skipped the request


def test_set_zero_takes_the_current_angle(make_arm):
    arm, bus = make_arm()
    bus.motors["gripper"].position_rad = 0.55  # motor angle: -0.55 rad on the joint
    assert arm.read_state().joints["gripper"].position_rad == pytest.approx(-0.55)
    before, offset = arm.set_zero("gripper")
    assert (before, offset) == (pytest.approx(-0.55), pytest.approx(0.55))
    assert arm.read_state().joints["gripper"].position_rad == pytest.approx(0.0)
    assert arm.config.joint("gripper").offset_rad == pytest.approx(0.55)
    assert bus.motors["gripper"].position_rad == 0.55  # nothing written to the motor
    # Opening from there: the motor turns negative from 0.55
    arm.enable_torque()
    arm.set_positions({"gripper": 1.0})
    assert bus.motors["gripper"].goal_rad == pytest.approx(-0.45)


def test_set_zero_needs_torque_off_and_a_known_joint(make_arm):
    arm, _ = make_arm()
    with pytest.raises(CommandError, match="unknown joint 'claw'"):
        arm.set_zero("claw")
    arm.enable_torque()
    with pytest.raises(StateError, match="torque is on"):
        arm.set_zero("gripper")


def test_goals_are_sent_with_speeds_that_arrive_together(make_arm):
    arm, bus = make_arm()
    arm.enable_torque()
    arm.read_state()
    sent = []
    real = bus.send_positions
    bus.send_positions = lambda goals: (sent.append(dict(goals)), real(goals))[1]
    # joint2 needs 0.6 rad at 2.0 rad/s (0.3 s): joint4 (0.06 rad) gets 0.2 rad/s
    arm.set_positions({"joint2": -0.6, "joint4": 0.06})
    limits = {n: v for n, (_, v) in sent[-1].items()}
    assert limits["joint2"] == pytest.approx(2.0)
    assert limits["joint4"] == pytest.approx(0.2)
    assert limits["joint1"] == pytest.approx(0.05)  # no farther to go: the floor
    assert limits["gripper"] == pytest.approx(2.5)  # force_pos: its own
