from pathlib import Path

import pytest
from toy_arm import toy_urdf_text

from skydive_b601 import ArmConfig, B601Arm
from skydive_b601.motors.mock import MockBus

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "b601_dm.yaml"


class FakeClock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


@pytest.fixture
def config() -> ArmConfig:
    return ArmConfig.load(CONFIG, port="mock")


@pytest.fixture
def clock() -> FakeClock:
    return FakeClock()


@pytest.fixture
def make_arm(config, clock):
    """make_arm(positions=None) -> (arm, bus), connected, on the fake clock."""
    made = []

    def make(positions=None, cfg=None):
        cfg = cfg or config
        bus = MockBus(cfg, positions=positions, clock=clock)
        arm = B601Arm(cfg, bus=bus, clock=clock)
        arm.connect()
        made.append(arm)
        return arm, bus

    yield make
    for arm in made:
        arm.disconnect()


@pytest.fixture
def toy_urdf(tmp_path) -> Path:
    path = tmp_path / "toy_arm.urdf"
    path.write_text(toy_urdf_text())
    return path
