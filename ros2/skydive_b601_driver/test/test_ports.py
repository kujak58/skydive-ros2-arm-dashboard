"""Serial port listing and the saved port."""

import os

import pytest
from skydive_b601_driver.ports import (
    load_offsets,
    load_port,
    save_offsets,
    save_port,
    serial_ports,
)


def test_by_id_names_first_and_no_duplicates(tmp_path):
    dev = tmp_path
    for name in ("ttyACM0", "ttyACM1", "ttyUSB0", "ttyS0"):
        (dev / name).touch()
    (dev / "serial" / "by-id").mkdir(parents=True)
    os.symlink(dev / "ttyACM1", dev / "serial" / "by-id" / "usb-HDSC_CDC_Device_0001-if00")
    assert serial_ports(str(dev)) == [
        f"{dev}/serial/by-id/usb-HDSC_CDC_Device_0001-if00",
        f"{dev}/ttyACM0",
        f"{dev}/ttyUSB0",
    ]


def test_no_adapters(tmp_path):
    assert serial_ports(str(tmp_path)) == []


def test_save_and_load(tmp_path):
    path = tmp_path / "state" / "port"
    assert load_port(path) == ""
    save_port(path, "/dev/serial/by-id/usb-x-if00")
    assert load_port(path) == "/dev/serial/by-id/usb-x-if00"
    assert load_port("") == ""
    save_port("", "/dev/ttyACM0")  # no file: kept nowhere, no error


def test_offsets_are_kept_in_a_json_file(tmp_path):
    path = tmp_path / "skydive" / "offsets.json"
    assert load_offsets(path) == {} and load_offsets("") == {}
    save_offsets(path, {"gripper": 0.55})
    assert load_offsets(path) == {"gripper": 0.55}
    save_offsets("", {"gripper": 1.0})  # "" = not kept: nothing written
    path.write_text('["gripper"]', encoding="utf-8")
    with pytest.raises(ValueError, match="not a"):
        load_offsets(path)
