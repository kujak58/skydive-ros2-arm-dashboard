"""EASY control: steps relative to the arm (skydive_b601.arm_frame)."""

import math
from pathlib import Path

import numpy as np
import pytest

from skydive_b601 import ArmConfig
from skydive_b601.arm_frame import arm_frame_step, tilt_and_twist
from skydive_b601.kinematics import Chain, PlanError

ROOT = Path(__file__).resolve().parents[1]
SEEED_URDF = ROOT / "third_party/seeed/src/rebotarm_bringup/description/DM/urdf/ReBot_Arm_DM.urdf"
pytestmark = pytest.mark.skipif(
    not SEEED_URDF.is_file(), reason="no Seeed URDF (scripts/b601.sh fetch)"
)


@pytest.fixture(scope="module")
def seeed():
    config = ArmConfig.load(ROOT / "config/b601_dm.yaml")
    chain = Chain.from_urdf(SEEED_URDF, config)
    # READY, swung 0.4 rad to the left: "along the arm" is not the base's x
    start = chain.vector(config.poses["ready"])
    start[0] = 0.4
    return chain, start


def wrist(chain, q):
    """joint4's point: EASY's tilt pivot (as the jog node finds it)."""
    link = dict(zip(chain.names, (c for c, _ in chain.joint_axes()), strict=True))["joint4"]
    return dict(chain.frames(q))[link][:3, 3]


def step(chain, q, translation, rotation):
    dp, dr = arm_frame_step(chain.forward(q), translation, rotation, wrist(chain, q))
    return chain.plan_jog(q, dp, dr, 0.25, 2.5, 50.0).waypoints[-1]


def test_left_goes_straight_across_the_arm_and_the_gripper_turns_with_it(seeed):
    chain, q = seeed
    end = step(chain, q, [0, 0.02, 0], [0, 0, 0])
    p0, p1 = chain.forward(q)[:3, 3], chain.forward(end)[:3, 3]
    across = np.array([-math.sin(0.4), math.cos(0.4), 0.0])
    assert p1 - p0 == pytest.approx(0.02 * across, abs=1e-3)  # a straight line
    assert end[0] > q[0]  # the base turns left
    assert end[4:] == pytest.approx(q[4:], abs=2e-3)  # the wrist does not turn back
    assert tilt_and_twist(chain.forward(end)) == pytest.approx(
        tilt_and_twist(chain.forward(q)), abs=2e-3
    )


def test_forward_and_up_go_along_the_arm_and_keep_joint1(seeed):
    chain, q = seeed
    p0 = chain.forward(q)[:3, 3]
    end = step(chain, q, [-0.03, 0, 0.02], [0, 0, 0])
    moved = chain.forward(end)[:3, 3] - p0
    along = np.array([math.cos(0.4), math.sin(0.4), 0.0])
    assert moved == pytest.approx(-0.03 * along + [0, 0, 0.02], abs=1e-3)
    assert end[0] == pytest.approx(q[0], abs=2e-3)
    assert tilt_and_twist(chain.forward(end)) == pytest.approx(
        tilt_and_twist(chain.forward(q)), abs=2e-3
    )


def test_tilt_turns_the_wrist_alone_and_takes_the_fingertips_down(seeed):
    chain, q = seeed
    end = step(chain, q, [0, 0, 0], [0, math.radians(20), 0])
    tilt, twist = tilt_and_twist(chain.forward(end))
    assert math.degrees(tilt) == pytest.approx(20, abs=0.6)
    assert math.degrees(twist) == pytest.approx(0, abs=0.2)
    changed = np.abs(end - q) > 2e-3
    assert list(np.array(chain.names)[changed]) == ["joint4"]
    assert chain.forward(end)[2, 3] < chain.forward(q)[2, 3] - 0.02  # down with it


def test_twist_turns_about_the_pointing_axis_also_when_tilted(seeed):
    chain, q = seeed
    tilted = step(chain, q, [0, 0, 0], [0, math.radians(40), 0])
    end = step(chain, tilted, [0, 0, 0], [math.radians(15), 0, 0])
    tilt, twist = tilt_and_twist(chain.forward(end))
    # 40 within the IK's tolerance (0.01 rad), kept by the twist
    assert math.degrees(tilt_and_twist(chain.forward(tilted))[0]) == pytest.approx(40, abs=0.6)
    assert tilt == pytest.approx(tilt_and_twist(chain.forward(tilted))[0], abs=2e-3)
    assert math.degrees(twist) == pytest.approx(15, abs=0.3)
    assert end[:5] == pytest.approx(tilted[:5], abs=2e-3)  # joint6 alone
    assert chain.forward(end)[:3, 3] == pytest.approx(chain.forward(tilted)[:3, 3], abs=1e-3)


def test_refused_over_the_base_and_with_a_third_rotation(seeed):
    chain, q = seeed
    over = np.eye(4)
    over[:3, 3] = [0.01, 0.0, 0.4]
    with pytest.raises(PlanError, match="over the base"):
        arm_frame_step(over, [0.02, 0, 0], [0, 0, 0])
    with pytest.raises(PlanError, match="twist and tilt only"):
        arm_frame_step(chain.forward(q), [0, 0, 0], [0, 0, 0.1])
