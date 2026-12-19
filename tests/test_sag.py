"""The sag model: holding torques from the URDF's masses, encoder <-> actual."""

from pathlib import Path

import numpy as np
import pytest
from toy_arm import toy_urdf_text

from skydive_b601 import ArmConfig
from skydive_b601.errors import ConfigError
from skydive_b601.kinematics import Chain
from skydive_b601.sag import SagModel

ROOT = Path(__file__).resolve().parents[1]
SEEED_URDF = ROOT / "third_party/seeed/src/rebotarm_bringup/description/DM/urdf/ReBot_Arm_DM.urdf"


@pytest.fixture
def toy(config):
    urdf = toy_urdf_text()
    chain = Chain.from_urdf(urdf, config)
    return chain, urdf


def test_holding_torques_match_a_numerical_derivative_of_the_potential(toy):
    chain, urdf = toy
    sag = SagModel.from_urdf(urdf, chain, {})
    frames_mass = sag._masses

    def potential(q):
        poses = dict(chain.frames(q))
        return sum(
            9.81 * m * (poses[n][:3, :3] @ c + poses[n][:3, 3])[2]
            for n, (m, c) in frames_mass.items()
            if n in poses
        )

    q = np.array([0.3, -0.8, -0.6, 0.4, 0.2, -0.1])
    numeric = [(potential(q + e) - potential(q - e)) / 2e-6 for e in np.eye(len(q)) * 1e-6]
    assert sag.holding_torques(q) == pytest.approx(numeric, abs=1e-5)


def test_no_rates_no_change_and_commanded_undoes_actual(toy):
    chain, urdf = toy
    q = np.array([0.1, -0.9, -0.5, 0.3, 0.0, 0.2])
    assert np.array_equal(SagModel.from_urdf(urdf, chain, {}).actual(q), q)
    sag = SagModel.from_urdf(urdf, chain, {"joint2": 0.03, "joint3": 0.01})
    actual = sag.actual(q)
    assert not np.allclose(actual, q)
    assert actual[[0, 3, 4, 5]] == pytest.approx(q[[0, 3, 4, 5]])  # only those joints sag
    assert sag.commanded(actual) == pytest.approx(q, abs=1e-4)


def test_unknown_joints_and_no_masses_are_refused(toy):
    chain, urdf = toy
    with pytest.raises(ConfigError, match=r"sag: unknown joints \['claw'\]"):
        SagModel.from_urdf(urdf, chain, {"claw": 0.1})
    with pytest.raises(ConfigError, match="no <inertial>"):
        SagModel.from_urdf('<robot name="x"><link name="base_link"/></robot>', chain)


@pytest.mark.skipif(not SEEED_URDF.is_file(), reason="no Seeed URDF (scripts/b601.sh fetch)")
def test_b601_dm_measurements():
    # Fingertips measured on the arm, torque on: 37 cm at READY, on the table
    # (z 0) in this pose, 18 cm at REST
    config = ArmConfig.load(ROOT / "config/b601_dm.yaml")
    chain = Chain.from_urdf(SEEED_URDF, config)
    sag = SagModel.from_urdf(SEEED_URDF, chain)
    ready = chain.vector(config.poses["ready"])
    # The URDF's masses give the motors' torques at READY roughly (2.6 / -7.2 /
    # -2.0 N m against 4.2 / -8.5 / -2.1 measured)
    assert sag.holding_torques(ready)[1:4] == pytest.approx([2.64, -7.18, -1.98], abs=0.05)
    touch = np.array([0.3462, -1.6180, -0.9173, 0.2909, 0.1944, 0.2882])

    def z(q):
        return chain.forward(sag.actual(q))[2, 3]

    assert z(ready) == pytest.approx(0.370, abs=0.005)
    assert z(touch) == pytest.approx(0.0, abs=0.005)
    assert z(np.zeros(6)) == pytest.approx(0.182, abs=0.005)
    assert chain.forward(touch)[2, 3] == pytest.approx(0.071, abs=0.002)  # without it


def test_a_guess_near_the_answer_gives_the_same_answer(toy):
    chain, urdf = toy
    sag = SagModel.from_urdf(urdf, chain, {"joint2": 0.03, "joint3": 0.01})
    q = np.array([0.1, -0.9, -0.5, 0.3, 0.0, 0.2])
    actual = sag.actual(q)
    assert sag.commanded(actual, guess=q + 0.01) == pytest.approx(q, abs=1e-4)
