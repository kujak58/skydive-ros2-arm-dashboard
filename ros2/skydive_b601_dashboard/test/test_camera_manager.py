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


FIVE_MP = "5MP USB Camera: 5MP USB Camera"
PATH_A = "platform-3610000.xhci-usb-0:2.2.3:1.0-video-index0"
PATH_B = "platform-3610000.xhci-usb-0:2.2.4:1.0-video-index0"
BY_ID_5MP = "usb-5MP_USB_Camera_5MP_USB_Camera_01.00.00-video-index0"


def plug(root, node, name=None, index=None, links=()):
    """A device node, its sysfs entry (name, index) and its /dev/v4l links."""
    (root / node).touch()
    if name is not None:
        sysfs = root.parent / "sys" / node
        sysfs.mkdir(parents=True, exist_ok=True)
        (sysfs / "name").write_text(name + "\n")
        (sysfs / "index").write_text(f"{index}\n")
    for link in links:
        (root / "v4l" / link).parent.mkdir(parents=True, exist_ok=True)
        os.symlink(root / node, root / "v4l" / link)


@pytest.fixture
def dev(tmp_path):
    # Two identical 5MP cameras (one serial: by-id names only the last one
    # plugged in), a Vimicro with by-id only, a bare video node, a bare
    # metadata node, and one that fails to open
    root = tmp_path / "dev"
    root.mkdir()
    plug(root, "video0", FIVE_MP, 0, ["by-path/" + PATH_A])
    plug(root, "video1", FIVE_MP, 1, ["by-path/" + PATH_A.replace("index0", "index1")])
    plug(root, "video2", FIVE_MP, 0, ["by-path/" + PATH_B, "by-id/" + BY_ID_5MP])
    plug(root, "video3", FIVE_MP, 1, ["by-path/" + PATH_B.replace("index0", "index1")])
    vimicro = "Vimicro USB Camera (Altair): Vimicro USB Camera (Altair)"
    plug(root, "video4", vimicro, 0, ["by-id/usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index0"])
    plug(root, "video5", vimicro, 1, ["by-id/usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index1"])
    plug(root, "video6", "Bare", 0)
    plug(root, "video7", "Bare", 1)
    plug(root, "video_broken")
    return root


def sys_of(dev):
    return str(dev.parent / "sys")


@pytest.fixture
def fake_camera(tmp_path):
    path = tmp_path / "fake_camera"
    path.write_text(FAKE_CAMERA)
    path.chmod(0o755)
    return str(path)


def test_one_entry_per_camera_by_usb_port(dev):
    assert video_devices(str(dev), sys_of(dev)) == [
        f"{dev}/v4l/by-path/{PATH_A}",
        f"{dev}/v4l/by-path/{PATH_B}",  # not again under its by-id name
        f"{dev}/v4l/by-id/usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index0",
        f"{dev}/video6",  # video7: metadata
        f"{dev}/video_broken",
    ]


def test_labels(dev):
    sys = sys_of(dev)
    assert label_of(f"{dev}/v4l/by-path/{PATH_A}", sys) == "5MP USB Camera · USB 2.2.3"
    assert label_of(f"{dev}/v4l/by-path/{PATH_B}", sys) == "5MP USB Camera · USB 2.2.4"
    by_id = f"{dev}/v4l/by-id/usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index0"
    assert label_of(by_id, sys) == "Vimicro USB Camera (Altair)"
    assert label_of(by_id, "/nonexistent") == "Vimicro USB Camera Altair"  # from the link
    assert label_of(f"{dev}/video6", sys) == "Bare"
    assert label_of(f"{dev}/video_broken", sys) == ""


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
    _, five_mp, vimicro = video_devices(str(dev), sys_of(dev))[:3]
    ros = Ros(
        dev_dir=str(dev),
        sys_dir=sys_of(dev),
        camera_executable=fake_camera,
        state_file=str(state_file),
    )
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
        assert listing[five_mp] == ("5MP USB Camera · USB 2.2.4", "/camera1/image_raw", "running")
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
    ros = Ros(
        dev_dir=str(dev),
        sys_dir=sys_of(dev),
        camera_executable=fake_camera,
        state_file=str(state_file),
    )
    try:
        assert ros.listing()[five_mp][1:] == ("/camera1/image_raw", "running")
        reply = ros.call(SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[vimicro]))
        assert list(reply.topics) == ["/camera0/image_raw"]
    finally:
        ros.close()


def test_a_failing_camera_says_why_and_a_missing_one_is_refused(dev, fake_camera):
    ros = Ros(dev_dir=str(dev), sys_dir=sys_of(dev), camera_executable=fake_camera)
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
    state_file.write_text(json.dumps({"names": {}, "running": [f"{dev}/video6"]}))
    ros = Ros(
        dev_dir=str(dev),
        sys_dir=sys_of(dev),
        camera_executable=fake_camera,
        state_file=str(state_file),
        cameras=f"{dev}/video_broken,{dev}/video6",
    )
    try:
        listing = ros.listing()
        assert listing[f"{dev}/video6"][1] == "/camera1/image_raw"
        assert json.loads(state_file.read_text())["running"] == [
            f"{dev}/video_broken",
            f"{dev}/video6",
        ]
    finally:
        ros.close()


def test_a_camera_saved_by_its_by_id_name_keeps_its_topic(dev, fake_camera, tmp_path):
    # Saved before cameras were known by USB port
    by_id = f"{dev}/v4l/by-id/{BY_ID_5MP}"
    state_file = tmp_path / "cameras.json"
    state_file.write_text(json.dumps({"names": {by_id: "camera3"}, "running": [by_id]}))
    ros = Ros(
        dev_dir=str(dev),
        sys_dir=sys_of(dev),
        camera_executable=fake_camera,
        state_file=str(state_file),
    )
    try:
        listing = ros.listing()
        assert by_id not in listing
        assert listing[f"{dev}/v4l/by-path/{PATH_B}"][1:] == ("/camera3/image_raw", "running")
        # The other identical camera gets its own topic
        other = f"{dev}/v4l/by-path/{PATH_A}"
        reply = ros.call(
            SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[by_id, other])
        )
        assert list(reply.topics) == ["/camera3/image_raw", "/camera0/image_raw"]
    finally:
        ros.close()


def test_a_camera_plugged_in_again_starts_again(dev, fake_camera, tmp_path):
    device = f"{dev}/v4l/by-path/{PATH_A}"
    ros = Ros(dev_dir=str(dev), sys_dir=sys_of(dev), camera_executable=fake_camera)
    try:
        ros.call(SetCameras, "/skydive/set_cameras", SetCameras.Request(devices=[device]))
        assert ros.listing()[device][2] == "running"
        # Unplugged: the camera program is stopped (it may not notice)
        os.unlink(device)
        end = time.monotonic() + 3.0
        while device not in ros.node._unplugged and time.monotonic() < end:
            ros.executor.spin_once(timeout_sec=0.1)
        assert device in ros.node._unplugged
        assert not ros.node._cameras[device].running
        os.symlink(dev / "video0", device)
        while ros.listing().get(device, ("", "", ""))[2] != "running" and time.monotonic() < end:
            ros.executor.spin_once(timeout_sec=0.1)
        assert ros.listing()[device][1:] == ("/camera0/image_raw", "running")
    finally:
        ros.close()
