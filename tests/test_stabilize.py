"""The wrist stabilizer (skydive_b601.stabilize)."""

import math
from pathlib import Path

import numpy as np
import pytest

from skydive_b601 import ArmConfig
from skydive_b601.kinematics import Chain
from skydive_b601.stabilize import MAX_CORRECTION_RAD, WristStabilizer

ROOT = Path(__file__).resolve().parents[1]
SEEED_URDF = ROOT / "third_party/seeed/src/rebotarm_bringup/description/DM/urdf/ReBot_Arm_DM.urdf"
pytestmark = pytest.mark.skipif(
    not SEEED_URDF.is_file(), reason="no Seeed URDF (scripts/b601.sh fetch)"
)


@pytest.fixture(scope="module")
def seeed():
    config = ArmConfig.load(ROOT / "config/b601_dm.yaml")
    chain = Chain.from_urdf(SEEED_URDF, config)
    return chain, config, WristStabilizer.from_chain(chain)


def test_joint2_and_joint3_turn_about_the_wrists_axis(seeed):
    _, _, stabilize = seeed
    assert stabilize.wrist == "joint4"
    assert stabilize.signs == {"joint2": -1.0, "joint3": 1.0}


def test_the_gripper_keeps_its_planned_angle_while_the_arm_is_behind(seeed):
    chain, config, stabilize = seeed
    goal = dict(config.poses["ready"]) | {"joint1": 0.3, "joint5": 0.2, "joint6": -0.4}
    measured = goal | {"joint2": goal["joint2"] + 0.08, "joint3": goal["joint3"] - 0.05}
    planned = chain.forward(chain.vector(goal))[:3, :3]
    # Sent as planned: the wrist is ahead, the gripper turned 0.13 rad off
    late = chain.forward(
        chain.vector(
            {**goal, "joint4": goal["joint4"]}
            | {"joint2": measured["joint2"], "joint3": measured["joint3"]}
        )
    )[:3, :3]
    assert math.acos((np.trace(planned.T @ late) - 1) / 2) == pytest.approx(0.13, abs=1e-3)
    # Stabilized: the gripper points as planned where the arm is now
    sent = stabilize(goal, measured)
    now = {**sent, "joint2": measured["joint2"], "joint3": measured["joint3"]}
    assert chain.forward(chain.vector(now))[:3, :3] == pytest.approx(planned, abs=1e-9)
    assert {n: sent[n] for n in goal if n != "joint4"} == {
        n: goal[n] for n in goal if n != "joint4"
    }


def test_nothing_changes_when_the_arm_is_there(seeed):
    _, config, stabilize = seeed
    goal = dict(config.poses["ready"])
    assert stabilize(goal, goal) == goal
    assert stabilize({"joint1": 0.1}, goal) == {"joint1": 0.1}  # no wrist goal


def test_the_correction_is_capped_and_kept_within_the_limits(seeed):
    _, config, stabilize = seeed
    goal = dict(config.poses["ready"]) | {"joint4": 0.0}
    # joint2 1 rad below its goal: the wrist would turn back 1 rad, capped
    below = goal | {"joint2": goal["joint2"] - 1.0}
    assert stabilize(goal, below)["joint4"] == pytest.approx(-MAX_CORRECTION_RAD)
    above = goal | {"joint2": goal["joint2"] + 1.0}
    assert stabilize(goal, above)["joint4"] == pytest.approx(MAX_CORRECTION_RAD)
    upper = config.joint("joint4").upper_rad
    near_limit = goal | {"joint4": upper - 0.05}
    assert stabilize(near_limit, above)["joint4"] == pytest.approx(upper)
