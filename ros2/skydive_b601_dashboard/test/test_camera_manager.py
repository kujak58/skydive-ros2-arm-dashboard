"""The camera manager with a fake camera program and a fake /dev."""

import json
import os
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from skydive_b601_dashboard.camera_manager import CameraManager, label_of, video_devices
from skydive_b601_interfaces.srv import ListCameras, SetCameras

# Runs until stopped; a device whose name contains "broken" fails like
# v4l2_camera does when it cannot open the device.
FAKE_CAMERA = """#!/usr/bin/env python3
import sys, time
device = next(a.split(":=", 1)[1] for a in sys.argv if a.startswith("video_device:="))
print("[INFO] [1.0] [v4l2_camera]: Driver: uvcvideo", flush=True)
if "broken" in device:
    print("[ERROR] [1.0] [camera_calibration_parsers]: Unable to open camera calibration file")
    print(f"[ERROR] [1.0] [v4l2_camera]: Failed opening device {device}: Device or resource busy")
    sys.exit(1)
while True:
    time.sleep(0.1)
"""


@pytest.fixture
def dev(tmp_path):
    root = tmp_path / "dev"
    (root / "v4l" / "by-id").mkdir(parents=True)
    for i in range(5):
        (root / f"video{i}").touch()
    by_id = root / "v4l" / "by-id"
    os.symlink(root / "video0", by_id / "usb-5MP_USB_Camera_5MP_USB_Camera_01.00.00-video-index0")
    os.symlink(root / "video1", by_id / "usb-5MP_USB_Camera_5MP_USB_Camera_01.00.00-video-index1")
    os.symlink(root / "video2", by_id / "usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index0")
    os.symlink(root / "video3", by_id / "usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index1")
    (root / "video_broken").touch()
    return root


@pytest.fixture
def fake_camera(tmp_path):
    path = tmp_path / "fake_camera"
    path.write_text(FAKE_CAMERA)
    path.chmod(0o755)
    return str(path)


def test_devices_by_id_first_then_unnamed(dev):
    assert video_devices(str(dev)) == [
        f"{dev}/v4l/by-id/usb-5MP_USB_Camera_5MP_USB_Camera_01.00.00-video-index0",
        f"{dev}/v4l/by-id/usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index0",
        f"{dev}/video4",
        f"{dev}/video_broken",
    ]


def test_labels():
    by_id = "/dev/v4l/by-id/"
    assert label_of(by_id + "usb-5MP_USB_Camera_5MP_USB_Camera_01.00.00-video-index0") == (
        "5MP USB Camera 01.00.00"
    )
    assert label_of(by_id + "usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index0") == (
        "Vimicro USB Camera Altair"
    )
    assert label_of("/dev/video4") == ""


class Ros:
    def __init__(self, **params):
        rclpy.init()
        self.node = CameraManager(
            parameter_overrides=[Parameter(k, value=v) for k, v in params.items()]
        )
        self.client = rclpy.create_node("test_client")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.client)

    def call(self, srv_type, name, request):
        cli = self.client.create_client(srv_type, name)
        assert cli.wait_for_service(timeout_sec=2.0)
        future = cli.call_async(request)
        end = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.02)
        return future.result()

    def listing(self):
        reply = self.call(ListCameras, "/skydive/list_cameras", ListCameras.Request())
        return {
            d: (label, topic, state)
            for d, label, topic, state in zip(
                reply.devices, reply.labels, reply.topics, reply.states, strict=True
            )
        }

    def close(self):
        self.node.close()
        self.executor.shutdown()
        self.node.destroy_node()
        self.client.destroy_node()
        rclpy.try_shutdown()


def test_start_stop_and_keep_for_the_next_start(dev, fake_camera, tmp_path):
    state_file = tmp_path / "state" / "cameras.json"
    five_mp, vimicro = video_devices(str(dev))[:2]
    ros = Ros(dev_dir=str(dev), camera_executable=fake_camera, state_file=str(state_file))
    try:
        assert all(state == "" for _, _, state in ros.listing().values())
        reply = ros.call(SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[vimicro]))
        assert reply.success, reply.message
        assert list(reply.topics) == ["/camera0/image_raw"]
        reply = ros.call(
            SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[vimicro, five_mp])
        )
        assert list(reply.topics) == ["/camera0/image_raw", "/camera1/image_raw"]
        listing = ros.listing()
        assert listing[five_mp] == ("5MP USB Camera 01.00.00", "/camera1/image_raw", "running")
        # Stop one: the other keeps running, its name stays
        ros.call(SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[five_mp]))
        listing = ros.listing()
        assert listing[vimicro][2] == ""
        assert listing[five_mp][1:] == ("/camera1/image_raw", "running")
        saved = json.loads(state_file.read_text())
        assert saved["running"] == [five_mp]
    finally:
        ros.close()
    # Next start: the saved camera again, under the same topic
    ros = Ros(dev_dir=str(dev), camera_executable=fake_camera, state_file=str(state_file))
    try:
        assert ros.listing()[five_mp][1:] == ("/camera1/image_raw", "running")
        reply = ros.call(SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[vimicro]))
        assert list(reply.topics) == ["/camera0/image_raw"]
    finally:
        ros.close()


def test_a_failing_camera_says_why_and_a_missing_one_is_refused(dev, fake_camera):
    ros = Ros(dev_dir=str(dev), camera_executable=fake_camera)
    try:
        broken = f"{dev}/video_broken"
        assert ros.call(
            SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[broken])
        ).success
        end = time.monotonic() + 3.0
        while ros.listing()[broken][2] == "running" and time.monotonic() < end:
            time.sleep(0.05)
        state = ros.listing()[broken][2]
        assert state == f"failed: Failed opening device {broken}: Device or resource busy"
        reply = ros.call(
            SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=["/dev/nothing"])
        )
        assert not reply.success
        assert reply.message == "no such device: /dev/nothing"
    finally:
        ros.close()


def test_the_cameras_parameter_replaces_the_saved_set(dev, fake_camera, tmp_path):
    state_file = tmp_path / "cameras.json"
    state_file.write_text(json.dumps({"names": {}, "running": [f"{dev}/video4"]}))
    ros = Ros(
        dev_dir=str(dev),
        camera_executable=fake_camera,
        state_file=str(state_file),
        cameras=f"{dev}/video_broken,{dev}/video4",
    )
    try:
        listing = ros.listing()
        assert listing[f"{dev}/video4"][1] == "/camera1/image_raw"
        assert json.loads(state_file.read_text())["running"] == [
            f"{dev}/video_broken",
            f"{dev}/video4",
        ]
    finally:
        ros.close()
