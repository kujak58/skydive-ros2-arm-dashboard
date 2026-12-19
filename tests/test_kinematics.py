import math
import os
from pathlib import Path

import numpy as np
import pytest

from skydive_b601 import ConfigError
from skydive_b601.kinematics import (
    Chain,
    PlanError,
    rotation_about,
    rotation_vector,
    rpy_matrix,
    rpy_of,
)

BENT = {"joint1": 0.3, "joint2": -1.0, "joint3": -1.2, "joint4": 0.4, "joint5": 0.2, "joint6": 0.5}
# In the image; on a PC, the copy scripts/b601.sh build fetched
SEEED_URDF = os.environ.get("SKYDIVE_URDF") or str(
    Path(__file__).resolve().parents[1]
    / "third_party/seeed/src/rebotarm_bringup/description/DM/urdf/ReBot_Arm_DM.urdf"
)


@pytest.fixture
def chain(config, toy_urdf):
    return Chain.from_urdf(toy_urdf, config)


@pytest.mark.parametrize("vector", [[0, 0, 0], [0.3, -0.2, 0.1], [0, 0, 3.0], [math.pi, 0, 0]])
def test_rotation_vector_round_trip(vector):
    back = rotation_vector(rotation_about(np.array(vector, dtype=float)))
    assert np.allclose(rotation_about(back), rotation_about(np.array(vector, dtype=float)))


def test_rpy_round_trip():
    assert np.allclose(rpy_of(rpy_matrix(0.1, -0.4, 2.0)), (0.1, -0.4, 2.0))


def test_chain_reads_the_arm_joints(chain):
    assert chain.names == tuple(f"joint{i}" for i in range(1, 7))
    # All joints at 0: the toy arm lies along +x at the shoulder height
    tip = chain.forward(np.zeros(6))[:3, 3]
    assert np.allclose(tip, [0.26 + 0.24 + 0.08 + 0.04 + 0.12, 0, 0.14])


def test_jacobian_matches_finite_differences(chain):
    q = chain.vector(BENT)
    jac = chain.jacobian(q)
    eps = 1e-6
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = eps
        a, b = chain.forward(q + dq), chain.forward(q - dq)
        assert np.allclose((a[:3, 3] - b[:3, 3]) / (2 * eps), jac[:3, i], atol=1e-5)
        w = rotation_vector(a[:3, :3] @ b[:3, :3].T) / (2 * eps)
        assert np.allclose(w, jac[3:, i], atol=1e-5)


def test_solve_reaches_a_pose_inside_the_limits(chain):
    target = chain.forward(chain.vector(BENT))
    result = chain.solve(target, chain.vector(BENT) + 0.1)
    assert result.converged
    assert np.allclose(chain.forward(result.positions)[:3, 3], target[:3, 3], atol=1e-3)
    far = target.copy()
    far[:3, 3] += [2.0, 0, 0]
    result = chain.solve(far, chain.vector(BENT))
    assert not result.converged
    assert np.all(result.positions >= chain.lower) and np.all(result.positions <= chain.upper)


def test_jog_moves_the_tool_in_a_straight_line(chain):
    q0 = chain.vector(BENT)
    p0 = chain.forward(q0)[:3, 3]
    plan = chain.plan_jog(q0, [0, 0, -0.04], [0, 0, 0], 0.05, 0.5, 50.0)
    assert plan.duration_s == pytest.approx(0.8)
    assert len(plan.waypoints) == 40
    for q in plan.waypoints:
        p = chain.forward(q)[:3, 3]
        assert abs(p[0] - p0[0]) < 2e-3 and abs(p[1] - p0[1]) < 2e-3  # on the line
    end = chain.forward(plan.waypoints[-1])
    assert np.allclose(end[:3, 3], p0 + [0, 0, -0.04], atol=1e-3)
    # The orientation is kept
    assert np.linalg.norm(rotation_vector(end[:3, :3] @ chain.forward(q0)[:3, :3].T)) < 0.01


def test_jog_rotates_about_the_base_axis_at_the_tool(chain):
    q0 = chain.vector(BENT)
    start = chain.forward(q0)
    plan = chain.plan_jog(q0, [0, 0, 0], [0, 0, math.radians(5)], 0.05, 0.5, 50.0)
    end = chain.forward(plan.waypoints[-1])
    assert np.allclose(end[:3, 3], start[:3, 3], atol=1e-3)  # the tool point stays
    turned = rotation_vector(end[:3, :3] @ start[:3, :3].T)
    assert np.allclose(turned, [0, 0, math.radians(5)], atol=0.01)


def test_a_jog_too_fast_for_a_joint_is_slowed_down_not_refused(chain):
    q0 = chain.vector(BENT)
    rate = 50.0
    plan = chain.plan_jog(q0, [0, 0, -0.04], [0, 0, 0], 5.0, 0.5, rate)  # 5 m/s asked
    assert plan.duration_s > 0.04 / 5.0  # slower than asked
    path = np.array([q0, *plan.waypoints])
    dt = plan.duration_s / len(plan.waypoints)
    assert np.all(np.abs(np.diff(path, axis=0)) / dt <= chain.max_velocity * 1.001)
    end = chain.forward(plan.waypoints[-1])[:3, 3]
    assert np.allclose(end, chain.forward(q0)[:3, 3] + [0, 0, -0.04], atol=1e-3)


def test_jog_out_of_reach_is_refused_whole(chain):
    # Stretching out: the arm passes its singularity before running out of reach
    with pytest.raises(PlanError, match="out of reach|singularity"):
        chain.plan_jog(chain.vector(BENT), [1.0, 0, 0], [0, 0, 0], 0.05, 0.5, 50.0)
    # Straight down into the base: joint limits
    with pytest.raises(PlanError, match="out of reach.*at the limit"):
        chain.plan_jog(chain.vector(BENT), [0, 0, -0.6], [0, 0, 0], 0.05, 0.5, 50.0)
    with pytest.raises(PlanError, match="empty step"):
        chain.plan_jog(chain.vector(BENT), [0, 0, 0], [0, 0, 0], 0.05, 0.5, 50.0)


def test_chain_errors(config, toy_urdf):
    with pytest.raises(ConfigError, match="no joints from 'base_link' to 'tool0'"):
        Chain.from_urdf(toy_urdf, config, tip="tool0")
    with pytest.raises(ConfigError, match="cannot read URDF"):
        Chain.from_urdf(Path("/nonexistent.urdf"), config)


@pytest.mark.skipif(not Path(SEEED_URDF).is_file(), reason="Seeed's URDF (SKYDIVE_URDF) not here")
def test_seeed_urdf_ready_pose(config):
    chain = Chain.from_urdf(SEEED_URDF, config)
    ready = chain.vector(config.poses["ready"])
    # As robot_state_publisher shows it (and the YAML's note on ready)
    assert np.allclose(chain.forward(ready)[:3, 3], [0.382, 0.0, 0.414], atol=2e-3)
    for step in ([0, 0, -0.04], [0.04, 0, 0], [0, 0.04, 0]):
        plan = chain.plan_jog(ready, step, [0, 0, 0], 0.05, 0.5, 50.0)
        end = chain.forward(plan.waypoints[-1])[:3, 3]
        assert np.allclose(end, chain.forward(ready)[:3, 3] + step, atol=1e-3)
