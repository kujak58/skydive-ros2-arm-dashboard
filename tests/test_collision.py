"""Self-collision against the URDF's collision shapes (collision.py)."""

import struct
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from test_kinematics import SEEED_URDF
from toy_arm import toy_urdf_text

from skydive_b601 import ArmRunner, CommandError, ConfigError
from skydive_b601.collision import CollisionModel, has_collision_shapes, read_stl
from skydive_b601.runner import pose_waypoints

pytest.importorskip("fcl")

ZEROS = {f"joint{i}": 0.0 for i in range(1, 7)}


@pytest.fixture
def speeds(config):
    return {j.name: j.max_velocity_rad_s for j in config.joints}


@pytest.fixture
def toy(tmp_path, config):
    path = tmp_path / "toy_arm.urdf"
    path.write_text(toy_urdf_text(collision=True))
    return CollisionModel.from_urdf(path, config)


def test_joined_links_and_those_touching_at_rest_are_not_checked(toy):
    assert ("link1", "link2") in toy.ignored  # joined by joint2
    assert ("base_link", "floor") in toy.ignored  # stands on it
    assert ("link1", "link4") not in toy.ignored
    assert toy.touching(toy.chain.vector(ZEROS)) == []


def test_a_motion_into_the_arm_is_refused(toy, speeds):
    why = toy.check_motion(ZEROS, {"joint3": -3.1}, speeds)
    assert why.startswith("link1 would hit link4")
    assert toy.check_motion(ZEROS, {"joint3": -2.0}, speeds) is None


def test_a_motion_below_the_floor_is_refused(toy, speeds):
    why = toy.check_motion(ZEROS, {"joint4": 1.5}, speeds)
    assert "would go below the floor (z 0 m)" in why


def test_without_a_floor_only_the_arm_is_checked(tmp_path, config, speeds):
    path = tmp_path / "toy_arm.urdf"
    path.write_text(toy_urdf_text(collision=True))
    model = CollisionModel.from_urdf(path, replace(config, floor_z_m=None))
    assert model.check_motion(ZEROS, {"joint4": 1.5}, speeds) is None


def test_the_path_is_checked_not_only_the_goal(toy, speeds):
    # Through the arm and out the other side: the goal itself is clear
    folded = {**ZEROS, "joint3": -3.1}
    assert toy.touching(toy.chain.vector(folded))
    start = {**ZEROS, "joint3": -2.0}
    assert toy.touching(toy.chain.vector(start)) == []
    assert toy.check_motion(start, folded, speeds) is not None


def test_the_arm_may_move_out_of_a_pose_that_touches(toy, speeds):
    folded = {**ZEROS, "joint3": -3.1}
    assert toy.check_motion(folded, {"joint3": -2.5}, speeds) is None


def test_a_jog_path(toy):
    start = toy.chain.vector(ZEROS)
    out = [start + np.array([0, 0, -0.1 * k, 0, 0, 0]) for k in range(1, 5)]
    assert toy.check_path([start, *out]) is None
    into = [start + np.array([0, 0, -0.8 * k, 0, 0, 0]) for k in range(1, 5)]
    assert "would hit" in toy.check_path([start, *into])


def test_no_collision_shapes(config, toy_urdf):
    assert not has_collision_shapes(toy_urdf)
    with pytest.raises(ConfigError, match="no <collision> shapes"):
        CollisionModel.from_urdf(toy_urdf, config)


def test_the_runner_refuses_what_the_check_refuses(make_arm):
    arm, _ = make_arm()
    seen = []

    def check(start, goal):
        seen.append((start["joint1"], goal["joint1"]))
        return "joint1 would hit joint2" if goal["joint1"] > 0.5 else None

    with ArmRunner(arm, motion_check=check) as runner:
        runner.enable_torque()
        runner.submit_command({"joint1": 0.2})
        with pytest.raises(CommandError, match="joint1 would hit joint2"):
            runner.submit_command({"joint1": 0.6})
        assert runner.goal()["joint1"] == pytest.approx(0.2)
    assert seen[0][1] == pytest.approx(0.2)


# STL meshes


def _tetra_binary() -> bytes:
    triangles = [
        ((0, 0, 0), (1, 0, 0), (0, 1, 0)),
        ((0, 0, 0), (0, 1, 0), (0, 0, 1)),
        ((0, 0, 0), (0, 0, 1), (1, 0, 0)),
        ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    ]
    out = b"\0" * 80 + struct.pack("<I", len(triangles))
    for tri in triangles:
        out += struct.pack("<12fH", 0, 0, 0, *[c for v in tri for c in v], 0)
    return out


def test_read_stl(tmp_path):
    binary = tmp_path / "t.stl"
    binary.write_bytes(_tetra_binary())
    vertices, triangles = read_stl(binary)
    assert len(vertices) == 4 and triangles.shape == (4, 3)
    ascii_ = tmp_path / "a.stl"
    ascii_.write_text(
        "solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\n"
        "endloop\nendfacet\nendsolid t\n"
    )
    vertices, triangles = read_stl(ascii_)
    assert vertices[triangles[0]].tolist() == [[0, 0, 0], [1, 0, 0], [0, 1, 0]]


def test_meshes_found_through_the_package_folder(tmp_path, config, speeds):
    # base_link a mesh in package://toy_pkg/..., the rest boxes
    package = tmp_path / "toy_pkg"
    (package / "meshes").mkdir(parents=True)
    (package / "meshes" / "base.stl").write_bytes(_tetra_binary())
    text = toy_urdf_text(collision=True).replace(
        '<geometry><box size="0.12 0.12 0.08"/></geometry>',
        '<geometry><mesh filename="package://toy_pkg/meshes/base.stl" scale="0.1 0.1 0.1"/>'
        "</geometry>",
    )
    urdf = package / "urdf" / "toy.urdf"
    urdf.parent.mkdir()
    urdf.write_text(text)
    model = CollisionModel.from_urdf(urdf, config)
    assert model.check_motion(ZEROS, {"joint4": 1.5}, speeds) is not None
    (package / "meshes" / "base.stl").unlink()
    with pytest.raises(ConfigError, match="base.stl"):
        CollisionModel.from_urdf(urdf, config)


# Seeed's URDF and meshes


@pytest.fixture(scope="module")
def seeed():
    from skydive_b601 import ArmConfig

    if not Path(SEEED_URDF).is_file():
        pytest.skip("Seeed's URDF (SKYDIVE_URDF) not here")
    config = ArmConfig.load(Path(__file__).resolve().parents[1] / "config/b601_dm.yaml")
    return CollisionModel.from_urdf(SEEED_URDF, config), config


def test_seeed_poses_are_clear_and_reachable(seeed):
    model, config = seeed
    speeds = {j.name: j.max_velocity_rad_s for j in config.joints}
    rest = {**ZEROS, **config.poses["rest"]}
    ready = {**ZEROS, **config.poses["ready"]}
    for pose in (rest, ready):
        assert model.touching(model.chain.vector(pose)) == []
    assert model.check_motion(rest, ready, speeds) is None
    assert model.check_motion(ready, rest, speeds) is None


def test_seeed_refuses_the_floor_and_the_arm(seeed):
    model, config = seeed
    speeds = {j.name: j.max_velocity_rad_s for j in config.joints}
    ready = {**ZEROS, **config.poses["ready"]}
    down = model.check_motion(ready, {"joint2": -2.9, "joint3": 0.0}, speeds)
    assert "below the floor" in down
    folded = model.check_motion(ZEROS, {"joint4": 1.5}, speeds)
    assert folded.startswith("link2 would hit link5")


def test_seeed_rest_from_a_bent_down_wrist_is_clear(seeed):
    # The YAML's REST stages from poses with the wrist bent down (as left by a
    # pick): the move the driver makes, checked against the URDF
    model, config = seeed
    chain, target = model.chain, config.poses["rest"]
    stages, rng, tried = config.pose_stages["rest"], np.random.default_rng(7), 0
    while tried < 40:
        q = rng.uniform(chain.lower, chain.upper)
        q[0], q[3] = rng.uniform(-1.2, 1.2), rng.uniform(0.6, chain.upper[3])
        if model.touching(q) or chain.forward(q)[2, 3] < 0.05:
            continue
        tried += 1
        start = {**chain.named(q), "gripper": 2.0}  # the fingers: both ends are checked
        waypoints, _ = pose_waypoints(start, target, stages, 1.0)
        path = [chain.vector(waypoints[0])]
        for a, b in zip(waypoints, waypoints[1:], strict=False):
            a, b = chain.vector(a), chain.vector(b)
            steps = max(1, int(np.ceil(np.max(np.abs(b - a)) / 0.01)))
            path += [a + (b - a) * k / steps for k in range(1, steps + 1)]
        assert model.check_path(path) is None, np.round(q, 2)
