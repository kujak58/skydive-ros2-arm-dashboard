"""The jog and the simulated cameras against the driver on its mock bus.

Needs Seeed's URDF ($SKYDIVE_URDF, set in the Docker image)."""

import os
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from skydive_b601_dashboard.jog_node import JogNode
from skydive_b601_dashboard.sim_camera_node import HEIGHT, WIDTH, SimCameraNode
from skydive_b601_driver.arm_node import B601ArmNode
from skydive_b601_interfaces.srv import Jog, MoveToPose
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

CONFIG = str(Path(__file__).resolve().parents[3] / "config" / "b601_dm.yaml")
URDF = os.environ.get("SKYDIVE_URDF", "")
pytestmark = pytest.mark.skipif(not Path(URDF).is_file(), reason="no Seeed URDF ($SKYDIVE_URDF)")


@pytest.fixture
def ros():
    rclpy.init()
    driver = B601ArmNode(
        parameter_overrides=[
            Parameter("config", value=CONFIG),
            Parameter("mock", value=True),
            Parameter("mock_start_pose", value="ready"),
            Parameter("urdf", value=URDF),
        ]
    )
    jog = JogNode(
        parameter_overrides=[Parameter("config", value=CONFIG), Parameter("urdf", value=URDF)]
    )
    client = rclpy.create_node("test_client")
    executor = SingleThreadedExecutor()
    for node in (driver, jog, client):
        executor.add_node(node)
    seen = {"pose": [], "active": []}
    client.create_subscription(PoseStamped, "tool_pose", seen["pose"].append, 10)
    client.create_subscription(Bool, "jog_active", lambda m: seen["active"].append(m.data), 10)
    seen["jog_node"] = jog
    yield executor, client, seen
    driver.close()
    executor.shutdown()
    for node in (driver, jog, client):
        node.destroy_node()
    rclpy.try_shutdown()


def spin_until(executor, condition, timeout_s=5.0):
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


def jog(executor, client, translation=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, 0.0), frame=""):
    return call(
        executor, client, Jog, "jog",
        Jog.Request(translation_m=list(translation), rotation_rad=list(rotation), frame=frame),
    )  # fmt: skip


def test_jog_needs_torque(ros):
    executor, client, seen = ros
    spin_until(executor, lambda: seen["pose"])
    # The jog node hears the driver's status a moment after the first pose
    end = time.monotonic() + 3.0
    response = jog(executor, client, (0.0, 0.0, -0.04))
    while "no driver" in response.message and time.monotonic() < end:
        response = jog(executor, client, (0.0, 0.0, -0.04))
    assert not response.success and "torque is off" in response.message


def test_jog_steps_move_the_tool(ros):
    executor, client, seen = ros
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    spin_until(executor, lambda: seen["pose"])
    start = seen["pose"][-1].pose.position
    assert (start.x, start.z) == pytest.approx((0.382, 0.414), abs=2e-3)  # ready

    first = jog(executor, client, (0.0, 0.0, -0.04))
    assert first.success, first.message
    second = jog(executor, client, (0.03, 0.0, 0.0))  # queued after the first
    assert second.success, second.message
    target = (start.x + 0.03, start.y, start.z - 0.04)

    def arrived():
        p = seen["pose"][-1].pose.position
        return (p.x, p.y, p.z) == pytest.approx(target, abs=3e-3)

    spin_until(executor, arrived, timeout_s=6.0)
    spin_until(executor, lambda: seen["active"][-1] is False)

    far = jog(executor, client, (0.0, 0.0, -1.0))
    assert not far.success and ("out of reach" in far.message or "singularity" in far.message)


def test_easy_steps_are_relative_to_the_arm(ros):
    executor, client, seen = ros
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    spin_until(executor, lambda: seen["pose"])
    start = seen["pose"][-1].pose.position
    radius = np.hypot(start.x, start.y)

    # LEFT swings the arm: the fingertips on a circle about the base, as high
    left = jog(executor, client, (0.0, 0.05, 0.0), frame="arm")
    assert left.success, left.message
    angle = 0.05 / radius

    def swung():
        p = seen["pose"][-1].pose.position
        return (p.x, p.y, p.z) == pytest.approx(
            (radius * np.cos(angle), radius * np.sin(angle), start.z), abs=3e-3
        )

    spin_until(executor, swung, timeout_s=6.0)
    spin_until(executor, lambda: seen["active"][-1] is False)

    bad = jog(executor, client, (0.02, 0.0, 0.0), frame="tool")
    assert not bad.success and "unknown frame 'tool'" in bad.message


def test_a_jog_the_collision_check_refuses_is_not_started(ros):
    executor, client, seen = ros
    node = seen["jog_node"]
    assert node._collision is not None  # Seeed's URDF has collision meshes
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    spin_until(executor, lambda: seen["pose"])
    real = node._collision.check_path
    paths = []

    def refuse(path):
        paths.append(path)
        return "link2 would hit link5 (test)"

    node._collision.check_path = refuse
    try:
        down = jog(executor, client, (0.0, 0.0, -0.02))
    finally:
        node._collision.check_path = real
    assert not down.success and down.message.endswith("link2 would hit link5 (test)")
    assert len(paths[0]) > 2  # the start and every waypoint
    assert not node._queue
    assert real(paths[0]) is None  # the real check lets this step through
    assert jog(executor, client, (0.0, 0.0, -0.02)).success


def test_stop_and_pose_moves_end_a_jog(ros):
    executor, client, seen = ros
    assert call(executor, client, Trigger, "enable_torque", Trigger.Request()).success
    spin_until(executor, lambda: seen["pose"])
    assert jog(executor, client, (0.0, 0.0, -0.08)).success
    spin_until(executor, lambda: seen["active"] and seen["active"][-1])
    assert call(executor, client, Trigger, "jog_stop", Trigger.Request()).success
    spin_until(executor, lambda: seen["active"][-1] is False)

    assert jog(executor, client, (0.0, 0.0, -0.08)).success
    response = call(executor, client, MoveToPose, "move_to_pose", MoveToPose.Request(pose="rest"))
    assert response.success
    spin_until(executor, lambda: seen["active"][-1] is False)  # the pose move wins


def test_sim_cameras_draw_the_arm(ros):
    executor, client, _ = ros
    camera = SimCameraNode(
        parameter_overrides=[
            Parameter("config", value=CONFIG),
            Parameter("urdf", value=URDF),
            Parameter("joint_states", value="joint_states"),
        ]
    )
    executor.add_node(camera)
    images = []
    client.create_subscription(Image, "side/image_raw", images.append, 2)
    try:
        spin_until(executor, lambda: images)
        image = images[-1]
        assert (image.width, image.height, image.encoding) == (WIDTH, HEIGHT, "rgb8")
        assert len(image.data) == WIDTH * HEIGHT * 3
        assert max(image.data) == 255  # something white (the arm) was drawn
    finally:
        executor.remove_node(camera)
        camera.destroy_node()


def test_a_wrist_limit_on_the_way_down_says_to_tilt_down():
    from skydive_b601_dashboard.jog_node import with_hint

    why = "out of reach on the way (4 mm, 1 deg off): joint4 at the limit"
    assert with_hint(why, [0, 0, -0.02]) == why + ": tilt the gripper down (PITCH DOWN) to go lower"
    assert with_hint(why, [0.02, 0, 0]) == why  # not going down
    other = "out of reach on the way (4 mm, 1 deg off): joint2 at the limit"
    assert with_hint(other, [0, 0, -0.02]) == other


def test_the_table_in_the_way_says_it_is_safe_and_how_to_get_closer():
    from skydive_b601_dashboard.jog_node import with_hint

    why = "gripper_left_link would go below the floor (z 0 m) at joint1 +0.00 rad"
    hinted = with_hint(why, [0, 0, -0.02])
    assert hinted.startswith(why + ": the table is in the way (safe")
    assert "5 mm step" in hinted and "close the grip" in hinted
    assert with_hint(why, [0.02, 0, 0]) == why  # not going down


def test_sag_correction_shows_and_plans_where_the_arm_sags_to():
    from skydive_b601_interfaces.msg import ArmStatus

    from skydive_b601 import ArmConfig

    rclpy.init()
    jog = None
    try:
        jog = JogNode(
            parameter_overrides=[
                Parameter("config", value=CONFIG),
                Parameter("urdf", value=URDF),
                Parameter("sag_correction", value=True),
            ]
        )
        chain = jog._chain
        ready = chain.vector(ArmConfig.load(CONFIG).poses["ready"])
        # READY: the fingertips 37 cm up, as measured (41.4 in the URDF)
        assert chain.forward(jog._actual(ready))[2, 3] == pytest.approx(0.370, abs=0.005)
        jog._status = ArmStatus(running=True, armed=True)
        jog._goal = ready
        jog._plan(Jog.Request(translation_m=[0.0, 0.0, -0.02], rotation_rad=[0.0, 0.0, 0.0]))
        start = chain.forward(jog._actual(ready))[:3, 3]
        end = chain.forward(jog._actual(jog._queue[-1]))[:3, 3]
        assert end - start == pytest.approx([0.0, 0.0, -0.02], abs=1e-3)
        # Sent as encoder angles: the shoulder is told farther than it goes
        assert not np.allclose(jog._queue[-1], jog._actual(jog._queue[-1]))
    finally:
        if jog is not None:
            jog.destroy_node()
        rclpy.try_shutdown()
