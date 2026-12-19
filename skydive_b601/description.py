"""Prepare the arm URDF for robot_state_publisher / RViz.

Seeed's ``ReBot_Arm_DM.urdf`` refers to its meshes as
``package://rebotarm_bringup/...``. That package need not be built: when the
URDF sits inside a folder named like the package (a plain clone of
reBotArmController_ROS2), the meshes are pointed at that folder with
``file://``. Joints that are not in the arm YAML (the stock gripper's fingers)
become fixed, so robot_state_publisher needs no state for them.
"""

from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from collections.abc import Iterable, Mapping
from pathlib import Path

from .errors import ConfigError

MOVING = ("revolute", "continuous", "prismatic", "floating", "planar")
_PACKAGE = re.compile(r"package://([^/]+)/")


def package_roots_near(urdf_path: Path, names: Iterable[str]) -> dict[str, Path]:
    """Folders above ``urdf_path`` named like the packages (``name`` -> folder)."""
    found = {}
    for name in names:
        for parent in urdf_path.resolve().parents:
            if parent.name == name:
                found[name] = parent
                break
    return found


def load_arm_urdf(
    urdf_path: str | Path,
    arm_joints: Iterable[str],
    package_roots: Mapping[str, str | Path] | None = None,
    freeze_others: bool = True,
) -> str:
    """The URDF text, with package:// meshes resolved where possible and the
    joints outside ``arm_joints`` fixed.

    ``package_roots`` maps package names to folders; packages not given are
    looked for among the URDF's parent folders, and left as package:// (for
    ROS to resolve) if not found there either.
    """
    path = Path(urdf_path)
    try:
        text = path.read_text()
    except OSError as exc:
        raise ConfigError(f"cannot read URDF {path}: {exc}") from exc
    try:
        root = ET.fromstring(text)
    except ET.ParseError as exc:
        raise ConfigError(f"{path}: not valid XML: {exc}") from exc
    if root.tag != "robot":
        raise ConfigError(f"{path}: the root element is <{root.tag}>, not <robot>")

    arm = set(arm_joints)
    joints = {j.get("name"): j for j in root.iter("joint")}
    missing = sorted(arm - set(joints))
    if missing:
        raise ConfigError(f"{path}: no joints {missing} (the arm YAML's joint names)")
    if freeze_others:
        for name, joint in joints.items():
            if name not in arm and joint.get("type") in MOVING:
                joint.set("type", "fixed")
                for tag in ("axis", "limit", "dynamics", "mimic", "safety_controller"):
                    for child in joint.findall(tag):
                        joint.remove(child)

    packages = {m for mesh in root.iter("mesh") for m in _PACKAGE.findall(mesh.get("filename", ""))}
    roots = {
        **package_roots_near(path, packages),
        **{k: Path(v) for k, v in (package_roots or {}).items()},
    }
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename", "")
        match = _PACKAGE.match(filename)
        if match and match.group(1) in roots:
            folder = roots[match.group(1)].resolve()
            mesh.set("filename", f"file://{folder}/{filename[match.end() :]}")
    return ET.tostring(root, encoding="unicode")
