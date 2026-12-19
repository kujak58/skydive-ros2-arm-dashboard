"""Start and stop USB cameras on request, and remember them.

The dashboard lists the video devices (list_cameras) and chooses the ones to
run (set_cameras). Each runs as its own v4l2_camera process publishing
/camera<N>/image_raw (rgb8). N stays with its device, and the devices running
are kept in state_file: the same cameras come back under the same topics on
the next start. Parameter cameras (comma-separated devices) replaces the
saved set at start.

Services (absolute: one per computer, not per arm):
  /skydive/list_cameras   skydive_b601_interfaces/ListCameras
  /skydive/set_cameras    skydive_b601_interfaces/SetCameras
"""

from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import sys
import threading
from collections import deque
from glob import glob
from pathlib import Path

import rclpy
from rclpy.node import Node
from skydive_b601_interfaces.srv import ListCameras, SetCameras

STOP_TIMEOUT_S = 3.0


# ---------- devices (no ROS) ----------


def video_devices(dev: str = "/dev") -> list[str]:
    """/dev/v4l/by-id/*-video-index0 (stable across replugging; index1 and up
    are metadata nodes) first, then /dev/video* that have no by-id name."""
    by_id = sorted(glob(f"{dev}/v4l/by-id/*-video-index0"))
    named = {os.path.realpath(p) for p in glob(f"{dev}/v4l/by-id/*")}
    plain = [p for p in glob(f"{dev}/video*") if os.path.realpath(p) not in named]
    plain.sort(key=lambda p: (len(p), p))  # video2 before video10
    return by_id + plain


def label_of(device: str) -> str:
    """A readable name from a by-id path ("" otherwise): usb-Vimicro_Vimicro_USB_Camera__Altair_
    -video-index0 -> "Vimicro USB Camera Altair"."""
    name = os.path.basename(device)
    if "/v4l/by-id/" not in device:
        return ""
    name = re.sub(r"^usb-", "", name)
    name = re.sub(r"-video-index\d+$", "", name)
    words = name.replace("_", " ").split()
    # by-id repeats the vendor in the product name: "5MP USB Camera 5MP USB Camera"
    for n in range(len(words) // 2, 0, -1):
        if words[:n] == words[n : 2 * n]:
            words = words[n:]
            break
    return " ".join(words)


class CameraState:
    """device -> camera name (camera0, camera1, ...), and the devices running."""

    def __init__(self, path: str | Path | None):
        self.path = Path(path) if path else None
        self.names: dict[str, str] = {}
        self.running: list[str] = []
        if self.path is None:
            return
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            self.names = {str(k): str(v) for k, v in data.get("names", {}).items()}
            self.running = [str(d) for d in data.get("running", [])]
        except (OSError, ValueError, AttributeError):
            pass  # no file yet, or unreadable: start empty

    def name(self, device: str) -> str:
        if device not in self.names:
            taken = set(self.names.values())
            self.names[device] = next(
                f"camera{i}" for i in range(len(taken) + 1) if f"camera{i}" not in taken
            )
        return self.names[device]

    def save(self) -> None:
        """Raises OSError when the file cannot be written."""
        if self.path is None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(self.path.suffix + ".tmp")
        tmp.write_text(
            json.dumps({"names": self.names, "running": self.running}, indent=1), "utf-8"
        )
        tmp.replace(self.path)


class CameraProcess:
    """One camera node in its own process (and process group). Its output goes
    to ours, prefixed; the last lines are kept to say why it ended."""

    def __init__(self, device: str, name: str, command: list[str]):
        self.device = device
        self.name = name
        self.tail: deque[str] = deque(maxlen=20)
        self.proc = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            errors="replace",
            start_new_session=True,
        )
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self) -> None:
        for line in self.proc.stdout:
            line = line.rstrip()
            self.tail.append(line)
            print(f"[{self.name}] {line}", flush=True)

    @property
    def running(self) -> bool:
        return self.proc.poll() is None

    def why(self) -> str:
        """Why it ended: its last error line (calibration files do not matter
        here), else its last line, else the exit code."""
        lines = [line for line in self.tail if "calibration" not in line]
        errors = [line for line in lines if "ERROR" in line or "rror" in line]
        text = (errors or lines or [f"exit code {self.proc.returncode}"])[-1]
        return re.sub(r"^\[[A-Z]+\] \[[0-9.]+\] \[[^]]*\]: ", "", text)  # drop the ROS log prefix

    def stop(self) -> None:
        if not self.running:
            return
        for sig in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                return
            try:
                self.proc.wait(STOP_TIMEOUT_S)
                return
            except subprocess.TimeoutExpired:
                continue


# ---------- the node ----------


class CameraManager(Node):
    def __init__(self, **kwargs):
        super().__init__("skydive_camera_manager", **kwargs)
        defaults = {
            "cameras": "",  # comma-separated devices; "" = the saved set
            "state_file": "",  # where names and the running set are kept ("" = nowhere)
            "dev_dir": "/dev",
            "camera_executable": "",  # "" = v4l2_camera's v4l2_camera_node
            "width": 640,
            "height": 480,
        }
        p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self._dev = p["dev_dir"]
        self._executable = p["camera_executable"]
        self._size = (p["width"], p["height"])
        self._state = CameraState(p["state_file"])
        self._cameras: dict[str, CameraProcess] = {}
        self._reported: set[str] = set()
        self.create_service(ListCameras, "/skydive/list_cameras", self._on_list)
        self.create_service(SetCameras, "/skydive/set_cameras", self._on_set)
        self.create_timer(1.0, self._watch)

        given = [d.strip() for d in p["cameras"].split(",") if d.strip()]
        start = given or self._state.running
        if start:
            present = [d for d in start if os.path.exists(d)]
            for d in start:
                if d not in present:
                    self.get_logger().warning(f"camera {d}: not plugged in")
            try:
                self._run(present, save=bool(given))
            except OSError as exc:
                self.get_logger().error(f"cannot start cameras: {exc}")

    def _command(self, device: str, name: str) -> list[str]:
        exe = self._executable
        if not exe:
            from ament_index_python.packages import get_package_prefix

            exe = str(Path(get_package_prefix("v4l2_camera")) / "lib/v4l2_camera/v4l2_camera_node")
        w, h = self._size
        return [
            exe, "--ros-args", "-r", f"__ns:=/{name}", "-r", "__node:=v4l2_camera",
            "-p", f"video_device:={device}", "-p", "output_encoding:=rgb8",
            "-p", f"image_size:=[{w},{h}]",
        ]  # fmt: skip

    def _run(self, devices: list[str], save: bool) -> list[str]:
        """Run exactly ``devices``; return their topics. A failed camera is restarted."""
        devices = list(dict.fromkeys(devices))
        for device in [d for d in self._cameras if d not in devices]:
            self._cameras.pop(device).stop()
            self.get_logger().info(f"camera {device}: stopped")
        for device in devices:
            camera = self._cameras.get(device)
            if camera is not None and camera.running:
                continue
            name = self._state.name(device)
            self._cameras[device] = CameraProcess(device, name, self._command(device, name))
            self._reported.discard(device)
            self.get_logger().info(f"camera {device}: started as /{name}/image_raw")
        if save:
            self._state.running = devices
            try:
                self._state.save()
            except OSError as exc:
                self.get_logger().warning(f"could not save the cameras: {exc}")
        return [f"/{self._state.name(d)}/image_raw" for d in devices]

    def _on_set(self, request: SetCameras.Request, response: SetCameras.Response):
        devices = [d for d in request.devices if d]
        missing = [d for d in devices if not os.path.exists(d)]
        try:
            response.topics = self._run([d for d in devices if d not in missing], save=True)
        except OSError as exc:
            response.success = False
            response.message = f"cannot start a camera: {exc}"
            return response
        response.success = not missing
        response.message = (
            f"no such device: {', '.join(missing)}"
            if missing
            else f"{len(devices)} camera(s) running"
        )
        return response

    def _on_list(self, _request, response: ListCameras.Response):
        devices = video_devices(self._dev)
        devices += [d for d in self._cameras if d not in devices]
        for device in devices:
            camera = self._cameras.get(device)
            response.devices.append(device)
            response.labels.append(label_of(device))
            if camera is None:
                response.topics.append("")
                response.states.append("")
            else:
                response.topics.append(f"/{camera.name}/image_raw")
                response.states.append("running" if camera.running else f"failed: {camera.why()}")
        return response

    def _watch(self) -> None:
        for device, camera in self._cameras.items():
            if not camera.running and device not in self._reported:
                self._reported.add(device)
                self.get_logger().error(f"camera {device} stopped: {camera.why()}")

    def close(self) -> None:
        for camera in self._cameras.values():
            camera.stop()
        self._cameras.clear()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
