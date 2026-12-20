import time

import pytest

from skydive_b601 import ArmRunner, B601Arm, CommandError, StateError
from skydive_b601.motors.mock import MockBus
from skydive_b601.runner import pose_waypoints


@pytest.fixture
def runner(config):
    """A real-time runner on the mock (the loop thread needs the real clock)."""
    bus = MockBus(config)
    arm = B601Arm(config, bus=bus)
    arm.connect()
    r = ArmRunner(arm, rate_hz=100.0, command_timeout_s=0.1)
    r.start()
    r.bus = bus
    yield r
    r.stop()
    arm.disconnect()


def wait_for(predicate, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError("condition not met in time")


def test_rate_must_fit_the_feedback_timeout(config):
    arm = B601Arm(config, bus=MockBus(config))
    with pytest.raises(ValueError, match="at most half of feedback_timeout_s"):
        ArmRunner(arm, rate_hz=10.0)


def test_commands_need_torque(runner):
    with pytest.raises(CommandError, match="torque is off"):
        runner.submit_command({"joint1": 0.1})


def test_command_reaches_the_motor_and_times_out_holding(runner):
    runner.enable_torque()
    runner.submit_command({"joint1": 0.2})
    wait_for(lambda: runner.latest_state().positions["joint1"] > 0.19)
    wait_for(lambda: runner.status().command_timed_out)
    status = runner.status()
    assert status.armed and status.running
    assert runner.goal()["joint1"] == pytest.approx(0.2)  # held, torque still on


def test_bad_command_raises_in_the_caller(runner):
    runner.enable_torque()
    with pytest.raises(CommandError, match="joint2: 1.0000 rad is outside"):
        runner.submit_command({"joint2": 1.0})
    assert runner.status().running


def test_move_to_pose(runner):
    runner.enable_torque()
    runner.submit_command({"joint1": 0.1})
    wait_for(lambda: runner.latest_state().positions["joint1"] > 0.09)
    duration = runner.move_to_pose("rest", speed_rad_s=1.0)
    assert duration == pytest.approx(0.1, abs=0.01)
    assert runner.status().pose == "rest"
    wait_for(lambda: runner.status().pose is None)
    wait_for(lambda: abs(runner.latest_state().positions["joint1"]) < 1e-3)
    with pytest.raises(CommandError, match="no pose 'home'"):
        runner.move_to_pose("home")


def test_fault_stops_the_loop(runner):
    runner.enable_torque()
    runner.bus.set_temperature("joint3", 150)
    wait_for(lambda: not runner.status().running)
    status = runner.status()
    assert status.faulted and not status.armed
    assert "joint3: temperature 150 C" in status.error
    assert status.stop_sent is True
    with pytest.raises(StateError, match="runner is not running"):
        runner.enable_torque()


def test_disable_torque(runner):
    runner.enable_torque()
    runner.disable_torque()
    assert not runner.status().armed
    assert runner.goal() is None


def test_pose_at_a_limit_ends_exactly_on_it(config):
    # joint4 0.12 -> its upper limit (1.5708 then) rounded 1 ulp past it if
    # interpolated at ratio 1.
    limit = next(j.upper_rad for j in config.joints if j.name == "joint4")
    poses = {**config.poses, "up": {**config.poses["rest"], "joint4": limit}}
    cfg = type(config)(**{**config.__dict__, "poses": poses})
    arm = B601Arm(cfg, bus=MockBus(cfg, positions={"joint4": 0.12}))
    arm.connect()
    with ArmRunner(arm) as runner:
        runner.enable_torque()
        runner.move_to_pose("up", speed_rad_s=20.0)
        wait_for(lambda: runner.status().pose is None)
        time.sleep(0.05)
        assert runner.status().running
        assert runner.goal()["joint4"] == limit
    arm.disconnect()


def test_unexpected_loop_error_turns_torque_off(runner, monkeypatch):
    runner.enable_torque()

    def broken():
        raise RuntimeError("bug")

    monkeypatch.setattr(runner._arm, "read_state", broken)
    wait_for(lambda: not runner.status().running)
    status = runner.status()
    assert status.faulted and not status.armed
    assert "control loop stopped: bug" in status.error
    assert not any(m.enabled for m in runner.bus.motors.values())


def test_timed_out_request_never_runs_later(runner):
    import threading

    ran = []
    slow = threading.Thread(target=lambda: runner._call(lambda: time.sleep(0.3), 1.0))
    slow.start()
    time.sleep(0.05)  # the loop is now busy in the slow request
    with pytest.raises(StateError, match="timed out after 0.05 s; not done"):
        runner._call(lambda: ran.append(1), 0.05)
    slow.join()
    time.sleep(0.05)
    assert ran == []
    with pytest.raises(StateError, match="still running after 0.05 s"):
        runner._call(lambda: time.sleep(0.2), 0.05)


def test_command_invalid_by_the_time_it_runs_is_dropped_and_held(runner):
    runner.enable_torque()
    with runner._lock:  # as if the held goal moved after submit_command checked it
        runner._command = {**runner._command, "joint2": 0.3}
    wait_for(lambda: runner.status().late_rejections == 1)
    status = runner.status()
    assert status.running and status.armed
    assert "joint2: 0.3000 rad is outside" in status.last_late_rejection
    assert runner.goal()["joint2"] == 0.0


def test_move_to_pose_in_stages(runner):
    # The YAML's stages for rest: to about READY, the wrist, then the fold
    stages = runner._arm.config.pose_stages["rest"]
    assert stages[0] == {"joint1": 0.0, "joint2": -0.6, "joint3": -1.0, "joint4": (-1.5359, 1.2)}
    assert stages[1] == ("joint4", "joint5", "joint6")
    runner.enable_torque()
    runner.submit_command({"joint2": -1.5, "joint3": -0.5, "joint4": 0.8})
    wait_for(lambda: runner.latest_state().positions["joint2"] < -1.49, timeout_s=3.0)
    pause = runner._arm.config.pose_stage_pause_s
    assert pause > 0
    duration = runner.move_to_pose("rest", speed_rad_s=2.0)
    # joint2 -1.5 -> -0.6 and joint3 -0.5 -> -1.0; joint4 0.8 -> 0; the fold (1.0)
    assert duration == pytest.approx(0.45 + pause + 0.4 + pause + 0.5, abs=0.01)
    time.sleep(0.2)  # on the way to the waypoint: the wrist has not moved
    goal = runner.goal()
    assert -1.5 < goal["joint2"] < -0.6
    assert -1.0 < goal["joint3"] < -0.5
    assert goal["joint4"] == pytest.approx(0.8)
    time.sleep(0.45 + pause + 0.4 + pause / 2 - 0.2)  # after the wrist, before the fold
    goal = runner.goal()
    assert (goal["joint2"], goal["joint3"]) == pytest.approx((-0.6, -1.0))
    assert goal["joint4"] == pytest.approx(0.0)
    wait_for(lambda: runner.status().pose is None, timeout_s=3.0)
    rest = runner._arm.config.poses["rest"]
    assert {n: runner.goal()[n] for n in rest} == rest


def test_pose_waypoints_skip_the_waypoint_with_nothing_to_make_room_for():
    stages = [{"joint2": -0.6}, ["joint4"], ["joint2"]]
    target = {"joint2": 0.0, "joint4": 0.0}
    bent, _ = pose_waypoints({"joint2": -0.3, "joint4": 0.8}, target, stages, 1.0)
    assert [w["joint2"] for w in bent] == [-0.3, -0.6, -0.6, 0.0]  # out, then in
    straight, durations = pose_waypoints({"joint2": -0.3, "joint4": 0.02}, target, stages, 1.0)
    assert [w["joint2"] for w in straight] == [-0.3, -0.3, 0.0]
    assert durations == pytest.approx([0.02, 0.3])
    at_rest, durations = pose_waypoints(target, target, stages, 1.0)
    assert at_rest == [target] and durations == []


def test_a_range_waypoint_moves_a_joint_into_it_only_when_outside():
    stages = [{"joint2": -0.6, "joint4": (-1.0, 1.2)}, ["joint4"], ["joint2"]]
    target = {"joint2": 0.0, "joint4": 0.0}
    deep, _ = pose_waypoints({"joint2": -0.3, "joint4": 1.9}, target, stages, 1.0)
    assert [w["joint4"] for w in deep] == [1.9, 1.2, 0.0, 0.0]  # brought to 1.2 on the way
    bent, _ = pose_waypoints({"joint2": -0.3, "joint4": 0.8}, target, stages, 1.0)
    assert [w["joint4"] for w in bent] == [0.8, 0.8, 0.0, 0.0]  # in the range: stays
    up, _ = pose_waypoints({"joint2": -0.3, "joint4": -1.4}, target, stages, 1.0)
    assert [w["joint4"] for w in up] == [-1.4, -1.0, 0.0, 0.0]


def test_ready_leaves_the_gripper_where_it_is(runner):
    runner.enable_torque()
    runner.submit_command({"gripper": 1.5, "joint1": 0.3})
    wait_for(lambda: runner.latest_state().positions["gripper"] > 1.49)
    assert "gripper" not in runner._arm.config.poses["ready"]
    runner.move_to_pose("ready", speed_rad_s=2.0)
    wait_for(lambda: runner.status().pose is None, timeout_s=3.0)
    assert runner.goal()["joint2"] == -1.0
    assert runner.goal()["gripper"] == pytest.approx(1.5)  # what it holds stays held


def test_pose_waypoints_close_the_gripper_last_at_its_own_speed():
    start = {"joint1": 0.5, "joint2": 0.0, "gripper": 2.5}
    target = {"joint1": 0.0, "joint2": 0.0, "gripper": 0.0}
    waypoints, durations = pose_waypoints(
        start, target, [("joint1", "joint2"), ("gripper",)], 0.25, 0.0, {"gripper": 2.5}
    )
    assert waypoints[-2] == {"joint1": 0.0, "joint2": 0.0, "gripper": 2.5}  # arm first
    assert waypoints[-1]["gripper"] == 0.0
    assert durations == [pytest.approx(2.0), pytest.approx(1.0)]  # 0.5/0.25, 2.5/2.5


def test_gripper_alone_moves_within_its_travel(runner):
    runner.enable_torque()
    runner.submit_command({"gripper": 4.7})
    wait_for(lambda: runner.latest_state().positions["gripper"] > 4.69, timeout_s=3.0)
    with pytest.raises(CommandError, match=r"gripper: 4.8000 rad is outside \[0, 4.7\]"):
        runner.submit_command({"gripper": 4.8})
    with pytest.raises(CommandError, match="gripper: -0.1000 rad is outside"):
        runner.submit_command({"gripper": -0.1})


def test_pose_move_segments():
    from skydive_b601.runner import _PoseMove

    a, b, c = {"j": 0.0, "k": 0.0}, {"j": 1.0, "k": 0.0}, {"j": 1.0, "k": 2.0}
    move = _PoseMove("p", [a, b, c], [1.0, 2.0], started_s=0.0)
    assert move.duration_s == 3.0
    assert move.goal(0.5) == {"j": 0.5, "k": 0.0}
    assert move.goal(2.0) == {"j": 1.0, "k": 1.0}
    assert move.goal(3.0) is None


def test_a_goal_filter_changes_what_is_sent_not_the_goal_held(config):
    bus = MockBus(config)
    arm = B601Arm(config, bus=bus)
    arm.connect()

    def nudge(goal, measured):
        assert set(measured) >= {"joint1"}
        return {**goal, "joint1": goal["joint1"] + 0.1}

    runner = ArmRunner(arm, rate_hz=100.0, command_timeout_s=0.5, goal_filter=nudge)
    runner.start()
    try:
        runner.enable_torque()
        runner.submit_command({"joint1": 0.2})
        wait_for(lambda: runner.latest_state().positions["joint1"] > 0.29)
        assert runner.goal()["joint1"] == pytest.approx(0.2)
    finally:
        runner.stop()
        arm.disconnect()
