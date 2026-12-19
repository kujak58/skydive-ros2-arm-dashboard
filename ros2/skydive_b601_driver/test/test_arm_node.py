"""Drive the node through ROS topics and services on skydive_b601's mock bus."""

import os
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from skydive_b601_driver.arm_node import B601ArmNode
from skydive_b601_interfaces.msg import ArmStatus
from skydive_b601_interfaces.srv import Connect, ListPorts, MoveToPose
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

CONFIG = str(Path(__file__).resolve().parents[3] / "config" / "b601_dm.yaml")
URDF = os.environ.get("SKYDIVE_URDF", "")  # Seeed's, in the Docker image


@pytest.fixture
def ros():
    rclpy.init()
    node = B601ArmNode(
        parameter_overrides=[
            Parameter("config", value=CONFIG),
            Parameter("mock", value=True),
            Parameter("command_timeout_s", value=0.1),
        ]
    )
    client = rclpy.create_node("test_client")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(client)
    seen = {"states": [], "status": []}
    client.create_subscription(JointState, "joint_states", seen["states"].append, 10)
    client.create_subscription(ArmStatus, "arm_status", seen["status"].append, 10)
    publisher = client.create_publisher(JointState, "joint_command", 10)
    yield node, client, executor, seen, publisher
    node.close()
    executor.shutdown()
    node.destroy_node()
    client.destroy_node()
    rclpy.try_shutdown()


def spin_until(executor, condition, timeout_s=3.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.02)
        if condition():
            return
    raise AssertionError("condition not met in time")


def call(executor, client, srv_type, name, request):
    cli = client.create_client(srv_type, name)
    assert cli.wait_for_service(timeout_sec=2.0)
    future = cli.call_async(request)
    spin_until(executor, future.done)
    return future.result()


def position(seen, name):
    msg = seen["states"][-1]
    return msg.position[list(msg.name).index(name)]


def test_states_and_status_with_torque_off(ros):
    _, _, executor, seen, _ = ros
    spin_until(executor, lambda: seen["states"] and seen["status"])
    assert list(seen["states"][-1].name) == [
        *(f"joint{i}" for i in range(1, 7)),
        "gripper",
        "finger_left",
        "finger_right",
    ]
    status = seen["status"][-1]
    assert status.running and not status.armed and not status.faulted


def test_command_is_rejected_while_torque_is_off(ros):
    node, _, executor, seen, publisher = ros
    publisher.publish(JointState(name=["joint1"], position=[0.1]))
    spin_until(executor, lambda: seen["status"] and seen["status"][-1].rejected_commands == 1)
    assert "torque is off" in seen["status"][-1].last_rejection


def test_enable_command_move_to_pose_disable(ros):
    _, client, executor, seen, publisher = ros
    response = call(executor, client, Trigger, "enable_torque", Trigger.Request())
    assert response.success, response.message

    publisher.publish(JointState(name=["joint1"], position=[0.2]))
    spin_until(executor, lambda: seen["states"] and position(seen, "joint1") > 0.19)

    publisher.publish(JointState(name=["joint2"], position=[0.5]))  # above 0: rejected
    spin_until(executor, lambda: seen["status"][-1].rejected_commands == 1)
    assert "joint2: 0.5000 rad is outside" in seen["status"][-1].last_rejection

    spin_until(executor, lambda: seen["status"][-1].command_timed_out)
    assert seen["status"][-1].armed  # holding

    response = call(
        executor,
        client,
        MoveToPose,
        "move_to_pose",
        MoveToPose.Request(pose="rest", speed_rad_s=1.0),
    )
    assert response.success, response.message
    assert response.duration_s == pytest.approx(0.2, abs=0.01)
    spin_until(executor, lambda: abs(position(seen, "joint1")) < 1e-3)
    spin_until(executor, lambda: seen["status"][-1].pose == "", timeout_s=8.0)
    # Already there: nothing to move, and the node lives on (an int 0 aborted it)
    response = call(executor, client, MoveToPose, "move_to_pose", MoveToPose.Request(pose="rest"))
    assert response.success, response.message
    assert response.duration_s == 0.0

    response = call(executor, client, MoveToPose, "move_to_pose", MoveToPose.Request(pose="home"))
    assert not response.success and "no pose 'home'" in response.message

    response = call(executor, client, Trigger, "disable_torque", Trigger.Request())
    assert response.success
    spin_until(executor, lambda: not seen["status"][-1].armed)


def test_shutdown_pose_must_exist():
    rclpy.init()
    try:
        with pytest.raises(Exception, match="shutdown_pose 'park' is not in the YAML's poses"):
            B601ArmNode(
                parameter_overrides=[
                    Parameter("config", value=CONFIG),
                    Parameter("mock", value=True),
                    Parameter("shutdown_pose", value="park"),
                ]
            )
    finally:
        rclpy.try_shutdown()


def test_close_moves_to_rest_before_torque_off(ros):
    node, client, executor, seen, publisher = ros
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    publisher.publish(JointState(name=["joint1"], position=[0.3]))
    spin_until(executor, lambda: seen["states"] and position(seen, "joint1") > 0.29)
    bus = node._arm._bus
    node.close()  # shutdown_pose defaults to rest
    assert abs(bus.motors["joint1"].position_rad) < 1e-3
    assert not any(m.enabled for m in bus.motors.values())


def test_joint_goal_only_while_torque_is_on(ros):
    _, client, executor, seen, publisher = ros
    goals = []
    client.create_subscription(JointState, "joint_goal", goals.append, 10)
    spin_until(executor, lambda: seen["states"])
    executor.spin_once(timeout_sec=0.1)
    assert goals == []
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    publisher.publish(JointState(name=["joint1"], position=[0.25]))
    spin_until(executor, lambda: goals and goals[-1].position[0] == 0.25)
    assert list(goals[-1].name)[0] == "joint1"


def test_a_fault_is_reported_and_logged_once(ros, monkeypatch):
    node, _, executor, seen, _ = ros
    logged = []
    monkeypatch.setattr(node.get_logger(), "error", lambda text, **_: logged.append(text))
    node._arm._bus.silence("joint4")  # torque off: the loop asks it every cycle
    spin_until(executor, lambda: seen["status"] and seen["status"][-1].faulted)
    status = seen["status"][-1]
    assert not status.running
    assert "joint4: no feedback for" in status.error
    spin_until(executor, lambda: logged)
    for _ in range(10):
        executor.spin_once(timeout_sec=0.05)
    assert len(logged) == 1
    assert logged[0].startswith("control loop stopped: joint4: no feedback for")
    assert "torque is off. Connect again (SETTINGS)" in logged[0]


def test_gripper_open_close_and_opening(ros):
    _, client, executor, seen, _ = ros
    response = call(executor, client, Trigger, "gripper_open", Trigger.Request())
    assert not response.success and "torque is off" in response.message
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success

    assert call(executor, client, Trigger, "gripper_open", Trigger.Request()).success
    spin_until(executor, lambda: position(seen, "gripper") > 4.69, timeout_s=4.0)
    assert position(seen, "finger_left") == pytest.approx(0.0375, abs=1e-4)
    assert position(seen, "finger_right") == pytest.approx(-0.0375, abs=1e-4)

    command = client.create_publisher(Float64, "gripper_command", 10)
    command.publish(Float64(data=0.5))
    spin_until(executor, lambda: abs(position(seen, "gripper") - 2.35) < 0.01, timeout_s=4.0)
    command.publish(Float64(data=1.5))
    spin_until(executor, lambda: seen["status"][-1].rejected_commands == 1)
    assert "gripper opening must be in [0, 1]" in seen["status"][-1].last_rejection

    assert call(executor, client, Trigger, "gripper_close", Trigger.Request()).success
    spin_until(executor, lambda: position(seen, "gripper") < 0.01, timeout_s=4.0)


def test_gripper_joint_must_be_force_pos():
    rclpy.init()
    try:
        with pytest.raises(Exception, match="gripper_joint 'joint6' is not a force_pos joint"):
            B601ArmNode(
                parameter_overrides=[
                    Parameter("config", value=CONFIG),
                    Parameter("mock", value=True),
                    Parameter("gripper_joint", value="joint6"),
                ]
            )
    finally:
        rclpy.try_shutdown()


def test_mock_can_start_in_a_pose_without_the_gripper():
    rclpy.init()
    try:
        node = B601ArmNode(
            parameter_overrides=[
                Parameter("config", value=CONFIG),
                Parameter("mock", value=True),
                Parameter("mock_start_pose", value="ready"),
            ]
        )
        try:
            positions = node._runner.latest_state().positions
            assert positions["joint2"] == pytest.approx(-1.0)
            assert positions["gripper"] == pytest.approx(0.0)
        finally:
            node.close()
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_mock_connects_at_start_and_lists_itself(ros):
    _, client, executor, seen, _ = ros
    spin_until(executor, lambda: seen["status"] and seen["status"][-1].connected)
    assert seen["status"][-1].port == "mock"
    ports = call(executor, client, ListPorts, "list_ports", ListPorts.Request())
    assert list(ports.ports) == ["mock"]
    assert ports.current == "mock"


def test_disconnect_and_connect_again(ros):
    _, client, executor, seen, _ = ros
    assert call(executor, client, Trigger, "disconnect", Trigger.Request()).success
    spin_until(executor, lambda: not seen["status"][-1].connected)
    assert not seen["status"][-1].running
    reply = call(executor, client, Trigger, "enable_torque", Trigger.Request())
    assert not reply.success
    assert "not connected" in reply.message
    reply = call(executor, client, Connect, "connect", Connect.Request(port=""))
    assert reply.success, reply.message
    spin_until(executor, lambda: seen["status"][-1].connected and seen["status"][-1].running)
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success


def test_connection_is_kept_while_torque_is_on(ros):
    _, client, executor, seen, _ = ros
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    for request, srv, name in (
        (Trigger.Request(), Trigger, "disconnect"),
        (Connect.Request(port="mock"), Connect, "connect"),
    ):
        reply = call(executor, client, srv, name, request)
        assert not reply.success
        assert "torque is on" in reply.message
    spin_until(executor, lambda: seen["status"][-1].armed and seen["status"][-1].connected)


def test_connect_again_recovers_from_a_fault(ros):
    node, client, executor, seen, _ = ros
    node._arm._bus.silence("joint4")
    spin_until(executor, lambda: seen["status"] and seen["status"][-1].faulted)
    reply = call(executor, client, Connect, "connect", Connect.Request(port=""))
    assert reply.success, reply.message
    spin_until(executor, lambda: seen["status"][-1].running and not seen["status"][-1].faulted)
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success


def test_without_a_port_the_node_waits_and_survives_a_bad_one(tmp_path):
    rclpy.init()
    node = None
    try:
        node = B601ArmNode(
            parameter_overrides=[
                Parameter("config", value=CONFIG),
                Parameter("port_file", value=str(tmp_path / "port")),
            ]
        )
        client = rclpy.create_node("test_client")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(client)
        statuses = []
        client.create_subscription(ArmStatus, "arm_status", statuses.append, 10)
        spin_until(executor, lambda: statuses)
        assert not statuses[-1].connected
        assert not statuses[-1].running
        assert statuses[-1].error == ""
        ports = call(executor, client, ListPorts, "list_ports", ListPorts.Request())
        assert ports.current == "" and ports.saved == ""
        reply = call(executor, client, Connect, "connect", Connect.Request(port=""))
        assert not reply.success and "no port" in reply.message
        reply = call(
            executor, client, Connect, "connect", Connect.Request(port="/dev/no-such-adapter")
        )
        assert not reply.success
        assert reply.message.startswith("/dev/no-such-adapter: ")
        assert not (tmp_path / "port").exists()  # only a port that worked is kept
        reply = call(executor, client, Trigger, "gripper_open", Trigger.Request())
        assert not reply.success and "not connected" in reply.message
        client.destroy_node()
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


def test_a_saved_zero_is_used_from_the_start(tmp_path):
    (tmp_path / "offsets.json").write_text('{"gripper": 0.55}', encoding="utf-8")
    rclpy.init()
    node = None
    try:
        node = B601ArmNode(
            parameter_overrides=[
                Parameter("config", value=CONFIG),
                Parameter("offsets_file", value=str(tmp_path / "offsets.json")),
            ]
        )
        assert node._config.joint("gripper").offset_rad == 0.55
        assert node._config.joint("joint1").offset_rad == 0.0
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


def test_gripper_zero_needs_torque_off(ros):
    node, client, executor, seen, _ = ros
    node._arm._bus.motors["gripper"].position_rad = 0.55
    spin_until(executor, lambda: seen["states"] and position(seen, "gripper") < -0.5)
    reply = call(executor, client, Trigger, "gripper_set_zero", Trigger.Request())
    assert reply.success, reply.message
    assert "-0.550 rad before" in reply.message
    spin_until(executor, lambda: abs(position(seen, "gripper")) < 1e-3)
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    reply = call(executor, client, Trigger, "gripper_set_zero", Trigger.Request())
    assert not reply.success and "torque is on" in reply.message


@pytest.mark.skipif(not Path(URDF).is_file(), reason="no Seeed URDF ($SKYDIVE_URDF)")
def test_commands_that_make_links_touch_are_refused():
    rclpy.init()
    node = B601ArmNode(
        parameter_overrides=[
            Parameter("config", value=CONFIG),
            Parameter("mock", value=True),
            Parameter("urdf", value=URDF),
        ]
    )
    client = rclpy.create_node("test_client")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(client)
    try:
        seen = {"states": [], "status": []}
        client.create_subscription(JointState, "joint_states", seen["states"].append, 10)
        client.create_subscription(ArmStatus, "arm_status", seen["status"].append, 10)
        publisher = client.create_publisher(JointState, "joint_command", 10)
        assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
        # At rest (all zeros) the wrist folds into link2
        publisher.publish(JointState(name=["joint4"], position=[1.5]))
        spin_until(executor, lambda: seen["status"] and seen["status"][-1].rejected_commands == 1)
        assert "link2 would hit link5" in seen["status"][-1].last_rejection
        publisher.publish(JointState(name=["joint1"], position=[0.3]))
        spin_until(executor, lambda: seen["states"] and position(seen, "joint1") > 0.29)
        assert seen["status"][-1].rejected_commands == 1
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        client.destroy_node()
        rclpy.try_shutdown()
