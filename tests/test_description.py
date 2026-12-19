import xml.etree.ElementTree as ET

import pytest
from toy_arm import toy_urdf_text

from skydive_b601 import ConfigError
from skydive_b601.description import load_arm_urdf

ARM = [f"joint{i}" for i in range(1, 7)]


def with_mesh(text: str) -> str:
    mesh = (
        '<link name="mesh_link"><visual><geometry>'
        '<mesh filename="package://rebotarm_bringup/description/DM/meshes/visual/a.stl"/>'
        "</geometry></visual></link>"
    )
    return text.replace("</robot>", mesh + "</robot>")


def joint_types(text: str) -> dict[str, str]:
    return {j.get("name"): j.get("type") for j in ET.fromstring(text).iter("joint")}


def test_other_joints_become_fixed(tmp_path):
    path = tmp_path / "arm.urdf"
    path.write_text(toy_urdf_text())
    types = joint_types(load_arm_urdf(path, ARM))
    assert types["finger"] == "fixed"
    assert types["joint3"] == "revolute"
    assert joint_types(load_arm_urdf(path, ARM, freeze_others=False))["finger"] == "prismatic"


def test_meshes_resolve_to_a_parent_folder_named_like_the_package(tmp_path):
    folder = tmp_path / "src" / "rebotarm_bringup" / "description" / "DM" / "urdf"
    folder.mkdir(parents=True)
    path = folder / "ReBot_Arm_DM.urdf"
    path.write_text(with_mesh(toy_urdf_text()))
    text = load_arm_urdf(path, ARM)
    expected = f"file://{tmp_path}/src/rebotarm_bringup/description/DM/meshes/visual/a.stl"
    assert expected in text


def test_meshes_left_for_ros_when_not_found(tmp_path):
    path = tmp_path / "arm.urdf"
    path.write_text(with_mesh(toy_urdf_text()))
    assert "package://rebotarm_bringup/" in load_arm_urdf(path, ARM)
    explicit = load_arm_urdf(path, ARM, package_roots={"rebotarm_bringup": tmp_path / "pkg"})
    assert f"file://{tmp_path}/pkg/description" in explicit


def test_errors(tmp_path):
    path = tmp_path / "arm.urdf"
    path.write_text(toy_urdf_text())
    with pytest.raises(ConfigError, match=r"no joints \['joint7'\]"):
        load_arm_urdf(path, [*ARM, "joint7"])
    with pytest.raises(ConfigError, match="cannot read URDF"):
        load_arm_urdf(tmp_path / "none.urdf", ARM)
    path.write_text("<robot")
    with pytest.raises(ConfigError, match="not valid XML"):
        load_arm_urdf(path, ARM)
