import copy
from pathlib import Path

import pytest
import yaml

from skydive_b601 import ArmConfig, ConfigError

CONFIG = Path(__file__).resolve().parents[1] / "config" / "b601_dm.yaml"


def raw() -> dict:
    return yaml.safe_load(CONFIG.read_text())


def test_shipped_config_loads():
    config = ArmConfig.load(CONFIG)
    arm = tuple(f"joint{i}" for i in range(1, 7))
    assert config.joint_names == (*arm, "gripper")
    assert config.port is None
    assert config.joint("joint1").motor_id == 0x01
    assert config.joint("joint1").feedback_id == 0x11
    assert config.joint("joint4").model == "4310"
    # READY leaves the gripper out; REST closes it, last
    assert "gripper" not in config.poses["ready"]
    assert config.poses["rest"] == {name: 0.0 for name in (*arm, "gripper")}
    assert config.pose_stages["rest"][-1] == ("gripper",)
    gripper = config.joint("gripper")
    assert (gripper.motor_id, gripper.feedback_id) == (0x07, 0x17)
    assert gripper.control == "force_pos" and gripper.force_ratio == 0.1
    assert config.force_pos_joints == ("gripper",)
    # Opening turns the motor negative, as on Seeed's B601-DM
    assert gripper.to_motor(1.0) == pytest.approx(-1.0)


def test_a_pose_may_set_the_gripper():
    data = raw()
    data["poses"]["open"] = {**data["poses"]["rest"], "gripper": 4.0}
    data["pose_stages"]["open"] = [["joint2", "joint3"], ["joint1", "joint4", "joint5", "joint6"],
                                   ["gripper"]]  # fmt: skip
    config = ArmConfig.from_dict(data)
    assert config.poses["open"]["gripper"] == 4.0
    assert config.pose_stages["open"][-1] == ("gripper",)


def test_port_override():
    assert ArmConfig.load(CONFIG, port="/dev/ttyACM9").port == "/dev/ttyACM9"


def test_motor_angle_mapping():
    data = raw()
    data["joints"][0].update(direction=-1, offset_rad=0.5)
    joint = ArmConfig.from_dict(data).joint("joint1")
    assert joint.to_motor(0.2) == pytest.approx(0.3)
    assert joint.from_motor(joint.to_motor(0.2)) == pytest.approx(0.2)


@pytest.mark.parametrize(
    "edit, message",
    [
        (lambda d: d.update(backend="robstride"), "backend must be one of"),
        (lambda d: d.update(interface="usb"), "interface must be one of"),
        (lambda d: d.update(extra=1), "unknown keys ['extra']"),
        (lambda d: d.pop("feedback_timeout_s"), "missing feedback_timeout_s"),
        (lambda d: d.update(feedback_timeout_s=0), "feedback_timeout_s must be > 0"),
        (lambda d: d.update(temperature_warn_c=120), "must be below temperature_limit_c"),
        (lambda d: d["joints"][1].update(name="joint1"), "duplicate names ['joint1']"),
        (lambda d: d["joints"][1].update(motor_id=1), "duplicate motor_id ['0x1']"),
        (lambda d: d["joints"][1].update(feedback_id=0x01), "both motor_id and feedback_id"),
        (lambda d: d["joints"][0].update(model="9999"), "joint joint1: model '9999'"),
        (lambda d: d["joints"][0].update(lower_rad=3.0), "joint joint1: lower_rad (3) must be"),
        (lambda d: d["joints"][0].update(direction=2), "direction must be 1 or -1"),
        (lambda d: d["joints"][0].update(max_velocity_rad_s=-1), "max_velocity_rad_s must be > 0"),
        (lambda d: d["joints"][0].update(speed=1), "joint joint1: unknown keys ['speed']"),
        (lambda d: d["poses"]["rest"].pop("joint6"), "poses.rest: missing joints ['joint6']"),
        (
            lambda d: d["poses"]["rest"].update(joint2=0.5),
            "poses.rest: joint2 = 0.5 rad is outside",
        ),
        (lambda d: d["poses"]["rest"].update(wrist=0.0), "poses.rest: unknown joint 'wrist'"),
        (
            lambda d: d["pose_stages"].update(home=[["joint1"]]),
            "pose_stages.home: no such pose",
        ),
        (
            lambda d: d["pose_stages"]["rest"][1].append("joint2"),
            "pose_stages.rest: every joint of the pose once",
        ),
        (
            lambda d: d["pose_stages"]["rest"].append(["claw"]),
            "unknown ['claw']",
        ),
        (lambda d: d["joints"][6].pop("force_ratio"), "joint gripper: missing force_ratio"),
        (lambda d: d["joints"][6].update(force_ratio=1.5), "force_ratio must be in (0, 1]"),
        (lambda d: d["joints"][6].update(control="torque"), "control must be one of"),
        (
            lambda d: d["joints"][0].update(force_ratio=0.1),
            "joint joint1: force_ratio is for control: force_pos only",
        ),
        (
            lambda d: d["poses"]["rest"].update(gripper=5.0),
            "poses.rest: gripper = 5 rad is outside",
        ),
        (
            lambda d: d["pose_stages"]["rest"].pop(),
            "missing ['gripper']",
        ),
        (
            lambda d: d["pose_stages"]["rest"].append({"joint4": 0.5}),
            "pose_stages.rest: joint4 in a waypoint after its list",
        ),
        (
            lambda d: d["pose_stages"]["rest"][0].update(joint2=0.5),
            "pose_stages.rest: joint2 = 0.5 rad is outside",
        ),
        (
            lambda d: d["pose_stages"]["rest"][0].update(joint4=[1.2, -1.0]),
            "pose_stages.rest: joint4 = [1.2, -1.0]: low above high",
        ),
        (
            lambda d: d["pose_stages"]["rest"][0].update(joint4=[-1.0, 3.0]),
            "pose_stages.rest: joint4 = 3 rad is outside",
        ),
        (
            lambda d: d["pose_stages"]["rest"][0].update(joint4=[0.1, 0.2, 0.3]),
            "joint4 must be a number or [low, high]",
        ),
        (
            lambda d: d["pose_stages"]["rest"][0].update(claw=1.0),
            "pose_stages.rest: unknown joint 'claw'",
        ),
        (lambda d: d["pose_stages"].update(rest="joint2"), "must be a list of joint lists"),
        (lambda d: d.update(pose_stage_pause_s=-1), "pose_stage_pause_s must be >= 0"),
    ],
)
def test_invalid_configs_name_the_problem(edit, message):
    data = copy.deepcopy(raw())
    edit(data)
    with pytest.raises(ConfigError) as info:
        ArmConfig.from_dict(data)
    assert message in str(info.value)


def test_load_names_the_file(tmp_path):
    path = tmp_path / "arm.yaml"
    path.write_text("backend: damiao\n")
    with pytest.raises(ConfigError, match=str(path)):
        ArmConfig.load(path)


def test_with_offsets_replaces_those_offsets_only():
    config = ArmConfig.load(CONFIG)
    zeroed = config.with_offsets({"gripper": 0.55})
    assert zeroed.joint("gripper").offset_rad == 0.55
    assert zeroed.joint("joint1") == config.joint("joint1")
    assert zeroed.joint("gripper").from_motor(0.55) == 0.0
    with pytest.raises(ConfigError, match=r"unknown joints \['claw'\]"):
        config.with_offsets({"claw": 0.1})
    with pytest.raises(ConfigError, match="gripper must be a number"):
        config.with_offsets({"gripper": "0.1"})
