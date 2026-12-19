import pytest
from skydive_b601_driver.conversions import Gripper, JointNames, RequestError

NAMES = JointNames(["joint1", "joint2", "joint3"])


def test_named_subset():
    assert NAMES.command(["joint3", "joint1"], [0.3, 0.1]) == {
        "joint3": 0.3,
        "joint1": 0.1,
    }


def test_unnamed_full_command_in_yaml_order():
    assert NAMES.command([], [0.1, 0.2, 0.3]) == {"joint1": 0.1, "joint2": 0.2, "joint3": 0.3}


@pytest.mark.parametrize(
    "names, positions, message",
    [
        ([], [0.1], "needs 3 positions in this order: ['joint1'"),
        (["joint1"], [0.1, 0.2], "name has 1 entries but position has 2"),
        (["joint9"], [0.1], "unknown joint 'joint9'"),
        (["joint1", "joint1"], [0.1, 0.2], "appears twice"),
    ],
)
def test_bad_messages(names, positions, message):
    with pytest.raises(RequestError) as info:
        NAMES.command(names, positions)
    assert message in str(info.value)


GRIPPER = Gripper("gripper", 0.0, 4.0, ["finger_left", "finger_right"], 0.05)


def test_gripper_opening_to_rad():
    assert GRIPPER.command(0.0) == {"gripper": 0.0}
    assert GRIPPER.command(0.5) == {"gripper": 2.0}
    assert GRIPPER.command(1.0) == {"gripper": 4.0}
    for bad in (-0.1, 1.1, float("nan")):
        with pytest.raises(RequestError, match="gripper opening must be in"):
            GRIPPER.command(bad)


def test_gripper_fingers_mirror_and_stay_in_the_urdf_travel():
    (left, lp, lv), (right, rp, rv) = GRIPPER.fingers(2.0, 1.0)
    assert (left, right) == ("finger_left", "finger_right")
    assert lp == pytest.approx(0.025) and rp == pytest.approx(-0.025)
    assert lv == pytest.approx(0.0125) and rv == pytest.approx(-0.0125)
    assert GRIPPER.fingers(-0.2, 0.0)[0][1] == 0.0  # zero a little off: clamped
    assert GRIPPER.fingers(4.5, 0.0)[0][1] == pytest.approx(0.05)
