"""Start and stop USB cameras on request, and remember them.

The dashboard lists the video devices (list_cameras) and chooses the ones to
run (set_cameras). A camera is known by the USB port it is plugged into
(/dev/v4l/by-path): identical cameras share one serial, so by-id names them
alike (only one link, moved to the last one plugged in). Each runs as its
own v4l2_camera process publishing /camera<N>/image_raw (rgb8). One that is
unplugged is stopped, and started again when it is plugged in again. N
stays with its device, and the devices running are kept in state_file: the
same cameras come back under the same topics on the next start. Parameter
cameras (comma-separated devices) replaces the saved set at start.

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
SYS_DIR = "/sys/class/video4linux"


# ---------- devices (no ROS) ----------


def _links(dev: str, kind: str) -> list[str]:
    return sorted(glob(f"{dev}/v4l/{kind}/*-video-index0"))


def _index(node: str, sys_dir: str) -> int:
    """The node's index on its device (0: the video; 1 and up: metadata), 0
    when sysfs does not say."""
    try:
        return int(Path(sys_dir, os.path.basename(node), "index").read_text().strip())
    except (OSError, ValueError):
        return 0


def video_devices(dev: str = "/dev", sys_dir: str = SYS_DIR) -> list[str]:
    """The cameras, each once: /dev/v4l/by-path/*-video-index0 (one per USB
    port, stable across replugging), then by-id for one without a by-path,
    then /dev/video* without either that are video nodes, not metadata."""
    found, seen = [], set()
    for path in _links(dev, "by-path") + _links(dev, "by-id"):
        real = os.path.realpath(path)
        if real not in seen:
            seen.add(real)
            found.append(path)
    named = {
        os.path.realpath(p) for kind in ("by-path", "by-id") for p in glob(f"{dev}/v4l/{kind}/*")
    }
    plain = [
        p
        for p in glob(f"{dev}/video*")
        if os.path.realpath(p) not in named and _index(os.path.realpath(p), sys_dir) == 0
    ]
    plain.sort(key=lambda p: (len(p), p))  # video2 before video10
    return found + plain


def _model(device: str, sys_dir: str) -> str:
    """The camera's name from sysfs: "5MP USB Camera: 5MP USB Camera" -> "5MP USB Camera"."""
    try:
        name = Path(sys_dir, os.path.basename(os.path.realpath(device)), "name").read_text().strip()
    except OSError:
        return ""
    head, sep, tail = name.partition(": ")
    return head if sep and head == tail else name


def _by_id_name(device: str) -> str:
    """usb-Vimicro_Vimicro_USB_Camera__Altair_-video-index0 -> "Vimicro USB Camera Altair"."""
    name = re.sub(r"^usb-", "", os.path.basename(device))
    name = re.sub(r"-video-index\d+$", "", name)
    words = name.replace("_", " ").split()
    # by-id repeats the vendor in the product name: "5MP USB Camera 5MP USB Camera"
    for n in range(len(words) // 2, 0, -1):
        if words[:n] == words[n : 2 * n]:
            words = words[n:]
            break
    return " ".join(words)


def label_of(device: str, sys_dir: str = SYS_DIR) -> str:
    """A readable name: the model, and for a by-path device its USB port
    ("5MP USB Camera · USB 2.2.4"), "" when nothing is known."""
    model = _model(device, sys_dir)
    if "/v4l/by-id/" in device:
        return model or _by_id_name(device)
    port = re.search(r"usb-\d+:([0-9.]+):", os.path.basename(device))
    if "/v4l/by-path/" in device and port:
        return f"{model or 'Camera'} · USB {port.group(1)}"
    return model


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
            # Kept under another path to the same node (a by-id path saved
            # before by-path): keep its name
            real = os.path.realpath(device)
            for old in [d for d in self.names if os.path.realpath(d) == real]:
                if os.path.exists(old) and old != device:
                    self.names[device] = self.names.pop(old)
                    return self.names[device]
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
            "sys_dir": SYS_DIR,  # /sys/class/video4linux: names, video or metadata node
            "camera_executable": "",  # "" = v4l2_camera's v4l2_camera_node
            "width": 640,
            "height": 480,
            # Frames per second: on a Jetson, 30 from two cameras took about two
            # cores (the conversion, then JPEG for the page), slowing the arm's
            # driver and jog; an agent looking at the page needs no more than 15
            "fps": 15,
        }
        p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self._dev = p["dev_dir"]
        self._sys = p["sys_dir"]
        self._executable = p["camera_executable"]
        self._size = (p["width"], p["height"])
        self._fps = int(p["fps"])
        self._state = CameraState(p["state_file"])
        self._cameras: dict[str, CameraProcess] = {}
        self._reported: set[str] = set()
        self._unplugged: set[str] = set()  # stopped with its device gone: restart on replug
        self.create_service(ListCameras, "/skydive/list_cameras", self._on_list)
        self.create_service(SetCameras, "/skydive/set_cameras", self._on_set)
        self.create_timer(1.0, self._watch)

        given = [d.strip() for d in p["cameras"].split(",") if d.strip()]
        start = [self._listed(d) for d in given or self._state.running]
        if start:
            present = [d for d in start if os.path.exists(d)]
            for d in start:
                if d not in present:
                    self.get_logger().warning(f"camera {d}: not plugged in")
            try:
                self._run(present, save=bool(given))
            except OSError as exc:
                self.get_logger().error(f"cannot start cameras: {exc}")

    def _listed(self, device: str) -> str:
        """The path the listing gives for the node ``device`` points to (a
        by-id path saved before by-path), else ``device``."""
        if not os.path.exists(device):
            return device
        real = os.path.realpath(device)
        return next(
            (d for d in video_devices(self._dev, self._sys) if os.path.realpath(d) == real), device
        )

    def _command(self, device: str, name: str) -> list[str]:
        exe = self._executable
        if not exe:
            from ament_index_python.packages import get_package_prefix

            exe = str(Path(get_package_prefix("v4l2_camera")) / "lib/v4l2_camera/v4l2_camera_node")
        w, h = self._size
        return [
            exe, "--ros-args", "-r", f"__ns:=/{name}", "-r", "__node:=v4l2_camera",
            "-p", f"video_device:={device}", "-p", "output_encoding:=rgb8",
            "-p", f"image_size:=[{w},{h}]", "-p", f"time_per_frame:=[1,{self._fps}]",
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
            self._unplugged.discard(device)
            self.get_logger().info(f"camera {device}: started as /{name}/image_raw")
        if save:
            self._state.running = devices
            try:
                self._state.save()
            except OSError as exc:
                self.get_logger().warning(f"could not save the cameras: {exc}")
        return [f"/{self._state.name(d)}/image_raw" for d in devices]

    def _on_set(self, request: SetCameras.Request, response: SetCameras.Response):
        devices = [self._listed(d) for d in request.devices if d]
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
        devices = video_devices(self._dev, self._sys)
        devices += [d for d in self._cameras if d not in devices]
        for device in devices:
            camera = self._cameras.get(device)
            response.devices.append(device)
            response.labels.append(label_of(device, self._sys))
            if camera is None:
                response.topics.append("")
                response.states.append("")
            else:
                response.topics.append(f"/{camera.name}/image_raw")
                response.states.append("running" if camera.running else f"failed: {camera.why()}")
        return response

    def _watch(self) -> None:
        for device, camera in list(self._cameras.items()):
            if camera.running and not os.path.exists(device):
                # Unplugged: v4l2_camera may keep the stale device open
                self.get_logger().warning(f"camera {device}: unplugged")
                camera.stop()
            if camera.running:
                continue
            if device not in self._reported:
                self._reported.add(device)
                self.get_logger().error(f"camera {device} stopped: {camera.why()}")
            # Unplugged, then plugged in again: start it again
            if not os.path.exists(device):
                self._unplugged.add(device)
            elif device in self._unplugged:
                self.get_logger().info(f"camera {device}: plugged in again")
                try:
                    self._run(list(self._cameras), save=False)
                except OSError as exc:
                    self.get_logger().error(f"cannot restart camera {device}: {exc}")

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
