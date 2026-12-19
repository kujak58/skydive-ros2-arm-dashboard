"""Simulated cameras: the arm drawn from joint_states, for trying the
dashboard without cameras (or without the arm, with mock:=true).

Each view is a flat projection (side, top, front) of the URDF's link origins,
the gripper fingers and a cube on the floor, published as sensor_msgs/Image
(rgb8) on ``<view>/image_raw`` (relative: the launch puts them under
/sim_camera).
"""

from __future__ import annotations

import signal

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, JointState

from skydive_b601 import ArmConfig
from skydive_b601.kinematics import Chain

WIDTH, HEIGHT = 480, 360
BACKGROUND = (10, 10, 10)
GRID = (34, 34, 34)
FLOOR = (90, 90, 90)
LINK = (225, 225, 225)
JOINT = (79, 209, 255)
TOOL = (255, 255, 255)
CUBE = (255, 120, 40)
CUBE_AT = (0.40, 0.12, 0.02)  # m, base frame: a 4 cm cube on the floor
CUBE_HALF = 0.02

# view -> (horizontal axis, sign, vertical axis, sign, centre of the view in m)
VIEWS = {
    "side": (0, 1.0, 2, 1.0, (0.15, 0.28)),  # from the robot's right: forward to the right
    "top": (1, -1.0, 0, 1.0, (0.0, 0.15)),  # from above: forward up, the robot's left on the left
    "front": (1, 1.0, 2, 1.0, (0.0, 0.28)),  # facing the robot: its left on the right
}
PIXELS_PER_M = 520.0


def _disk(radius: int) -> tuple[np.ndarray, np.ndarray]:
    r = np.arange(-radius, radius + 1)
    du, dv = np.meshgrid(r, r)
    inside = du**2 + dv**2 <= radius**2
    return du[inside], dv[inside]


class Canvas:
    def __init__(self, view: str) -> None:
        self.h_axis, self.h_sign, self.v_axis, self.v_sign, self.centre = VIEWS[view]
        self.image = np.empty((HEIGHT, WIDTH, 3), dtype=np.uint8)

    def project(self, point) -> tuple[float, float]:
        u = WIDTH / 2 + (self.h_sign * point[self.h_axis] - self.centre[0]) * PIXELS_PER_M
        v = HEIGHT / 2 - (self.v_sign * point[self.v_axis] - self.centre[1]) * PIXELS_PER_M
        return u, v

    def clear(self) -> None:
        self.image[:] = BACKGROUND
        step = int(PIXELS_PER_M * 0.1)  # 10 cm grid, through the base
        u0, v0 = self.project((0.0, 0.0, 0.0))
        self.image[:, int(u0) % step :: step] = GRID
        self.image[int(v0) % step :: step, :] = GRID
        if self.v_axis == 2 and 0 <= v0 < HEIGHT:  # the floor in side and front views
            self.image[int(v0) : int(v0) + 2, :] = FLOOR

    def dot(self, u: float, v: float, radius: int, color) -> None:
        du, dv = _disk(radius)
        uu, vv = np.round(u + du).astype(int), np.round(v + dv).astype(int)
        keep = (uu >= 0) & (uu < WIDTH) & (vv >= 0) & (vv < HEIGHT)
        self.image[vv[keep], uu[keep]] = color

    def line(self, a, b, width: int, color) -> None:
        (ua, va), (ub, vb) = self.project(a), self.project(b)
        n = max(2, int(np.hypot(ub - ua, vb - va)))
        for t in np.linspace(0.0, 1.0, n):
            self.dot(ua + (ub - ua) * t, va + (vb - va) * t, width, color)

    def box(self, centre, half: float, color) -> None:
        c = np.array(centre)
        lo, hi = self.project(c - half), self.project(c + half)
        u0, u1 = sorted((int(lo[0]), int(hi[0])))
        v0, v1 = sorted((int(lo[1]), int(hi[1])))
        self.image[max(0, v0) : max(0, v1), max(0, u0) : max(0, u1)] = color


class SimCameraNode(Node):
    def __init__(self, **kwargs):
        super().__init__("skydive_sim_camera", **kwargs)
        config_path = self.declare_parameter("config", "").value
        urdf = self.declare_parameter("urdf", "").value
        joint_states = self.declare_parameter("joint_states", "/b601/joint_states").value
        rate_hz = self.declare_parameter("rate_hz", 10.0).value
        self._finger = self.declare_parameter("finger_joint", "finger_left").value
        config = ArmConfig.load(config_path)
        self._chain = Chain.from_urdf(urdf, config)
        self._q = np.zeros(len(self._chain.names))
        self._opening = 0.0
        self._canvases = {view: Canvas(view) for view in VIEWS}
        self._image_publishers = {
            view: self.create_publisher(Image, f"{view}/image_raw", 2) for view in VIEWS
        }
        self.create_subscription(JointState, joint_states, self._on_states, 10)
        self.create_timer(1.0 / rate_hz, self._render)

    def _on_states(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position, strict=False))
        try:
            self._q = self._chain.vector(positions)
        except KeyError:
            return
        self._opening = positions.get(self._finger, self._opening)

    def _render(self) -> None:
        frames = self._chain.frames(self._q)
        points = [t[:3, 3] for _, t in frames]
        tool = frames[-1][1]
        side = tool[:3, 1]  # the fingers open along the tool's y; their tips at the tool point
        stamp = self.get_clock().now().to_msg()
        for view, canvas in self._canvases.items():
            canvas.clear()
            canvas.box(CUBE_AT, CUBE_HALF, CUBE)
            for a, b in zip(points, points[1:], strict=False):
                canvas.line(a, b, 4, LINK)
            for p in points[1:-1]:
                canvas.dot(*canvas.project(p), 6, JOINT)
            for sign in (1.0, -1.0):
                tip = tool[:3, 3] + side * sign * (0.012 + self._opening)
                canvas.line(points[-2], tip, 2, TOOL)
            canvas.dot(*canvas.project(points[-1]), 4, TOOL)
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = f"sim_{view}"
            msg.height, msg.width = HEIGHT, WIDTH
            msg.encoding = "rgb8"
            msg.step = WIDTH * 3
            msg.data = canvas.image.tobytes()
            self._image_publishers[view].publish(msg)


def _interrupt(_signum, _frame) -> None:
    raise KeyboardInterrupt


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = None
    try:
        node = SimCameraNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
