"""Cartesian jog of the arm's tool for the dashboard: one step per request.

A step is planned whole (``skydive_b601.kinematics``), then streamed to the
driver's ``joint_command`` at ``rate_hz``. It starts from the driver's held
goal (``joint_goal``), not the measured pose, so repeated steps do not sink
under gravity; a step asked for while one is moving starts where that one ends.
A step is in the base frame or, with frame "arm" (the dashboard's EASY mode),
relative to the arm (skydive_b601.arm_frame): see Jog.srv.
With sag_correction (recommended on the B601-DM), steps are planned where the
links sag to under their weight and sent as the encoder angles that put them
there (skydive_b601.sag).

Topics (relative: run it in the driver's namespace):
  joint_goal, joint_states, arm_status   in, from the driver
  joint_command   sensor_msgs/JointState   out: the arm joints, while moving
  tool_pose       geometry_msgs/PoseStamped  the tool in the base frame, measured
                  (with sag_correction: where the sagging arm puts it)
  jog_active      std_msgs/Bool (latched)  a step is being streamed
Services:
  jog       skydive_b601_interfaces/Jog
  jog_stop  std_srvs/Trigger   drop the steps left: the arm holds where it is
"""

from __future__ import annotations

import signal
import sys
from math import isfinite

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from skydive_b601_interfaces.msg import ArmStatus
from skydive_b601_interfaces.srv import Jog
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from skydive_b601 import ArmConfig, ArmError
from skydive_b601.arm_frame import arm_frame_step
from skydive_b601.collision import CollisionModel, has_collision_shapes
from skydive_b601.kinematics import IK_EVERY, Chain, PlanError, rotation_vector
from skydive_b601.sag import B601_DM_RAD_PER_NM, SagModel

# A step longer than this (queued steps included) is refused: a stuck button
# must not leave the arm moving for long.
MAX_QUEUE_S = 6.0


def quaternion(matrix: np.ndarray) -> tuple[float, float, float, float]:
    """x, y, z, w of a rotation matrix."""
    angle_axis = rotation_vector(matrix)
    angle = float(np.linalg.norm(angle_axis))
    if angle < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    x, y, z = angle_axis / angle * np.sin(angle / 2)
    return float(x), float(y), float(z), float(np.cos(angle / 2))


# Going down with the gripper level, the wrist (joint4) runs out of travel
# about 7 cm above the table: tilted down, the arm reaches the table.
WRIST_PITCH_JOINT = "joint4"
PITCH_DOWN_HINT = "tilt the gripper down (PITCH DOWN) to go lower"
TILT_DOWN_HINT = "tilt the gripper down (TILT DOWN) to go lower"  # the EASY mode's name
# Agents stop short of the table, afraid to hit it, and grip too high: at the
# table, a refusal says how to get the last millimetres, and that it is safe
TABLE_HINT = (
    "the table is in the way (safe: the arm never goes into it): try a 5 mm step, "
    "or close the grip here if the fingertips are at the table"
)


def with_hint(why: str, translation_m, frame: str = "") -> str:
    """A refusal with the next thing to try, when there is one."""
    if translation_m[2] < 0 and f"{WRIST_PITCH_JOINT} at the limit" in why:
        return f"{why}: {TILT_DOWN_HINT if frame == 'arm' else PITCH_DOWN_HINT}"
    if translation_m[2] < 0 and "below the floor" in why:
        return f"{why}: {TABLE_HINT}"
    return why


class JogNode(Node):
    def __init__(self, **kwargs):
        super().__init__("skydive_b601_jog", **kwargs)
        p = {
            name: self.declare_parameter(name, value).value
            for name, value in {
                "config": "",
                "urdf": "",
                "base_frame": "base_link",
                "tool_frame": "end_link",
                "rate_hz": 50.0,
                "linear_speed_m_s": 0.25,
                "angular_speed_rad_s": 2.5,
                "pose_rate_hz": 20.0,
                # The B601-DM sags under its weight past its encoders: plan and
                # show the tool where it is (skydive_b601.sag). Recommended on it
                "sag_correction": False,
            }.items()
        }
        if not p["config"] or not p["urdf"]:
            raise ArmError("parameters 'config' (arm YAML) and 'urdf' are needed")
        config = ArmConfig.load(p["config"])
        self._chain = Chain.from_urdf(p["urdf"], config, p["base_frame"], p["tool_frame"])
        # EASY's tilt pivot: the link the wrist pitch joint turns
        self._wrist_link = dict(
            zip(self._chain.names, (c for c, _ in self._chain.joint_axes()), strict=True)
        )[WRIST_PITCH_JOINT]
        self._sag = SagModel.from_urdf(p["urdf"], self._chain) if p["sag_correction"] else None
        if self._sag is not None:
            self.get_logger().info(f"sag correction on: {B601_DM_RAD_PER_NM} rad per N m")
        self._collision = None
        if has_collision_shapes(p["urdf"]):
            self._collision = CollisionModel.from_urdf(
                p["urdf"], config, p["base_frame"], p["tool_frame"], sag=p["sag_correction"]
            )
        else:
            self.get_logger().warning("no self-collision check: the URDF has no <collision>")
        self._base_frame = p["base_frame"]
        self._rate_hz = p["rate_hz"]
        self._linear = p["linear_speed_m_s"]
        self._angular = p["angular_speed_rad_s"]

        self._goal: np.ndarray | None = None  # the driver's held goal, chain order
        self._measured: np.ndarray | None = None
        self._status: ArmStatus | None = None
        self._queue: list[np.ndarray] = []  # waypoints still to send

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._command = self.create_publisher(JointState, "joint_command", 10)
        self._pose = self.create_publisher(PoseStamped, "tool_pose", 10)
        self._active = self.create_publisher(Bool, "jog_active", latched)
        self.create_subscription(JointState, "joint_goal", self._on_goal, 10)
        self.create_subscription(JointState, "joint_states", self._on_states, 10)
        self.create_subscription(ArmStatus, "arm_status", self._on_status, latched)
        self.create_service(Jog, "jog", self._on_jog)
        self.create_service(Trigger, "jog_stop", self._on_stop)
        self.create_timer(1.0 / self._rate_hz, self._tick)
        self.create_timer(1.0 / p["pose_rate_hz"], self._publish_pose)
        self._active.publish(Bool(data=False))
        self.get_logger().info(
            f"jog of {p['tool_frame']} in {p['base_frame']}: joints {list(self._chain.names)}"
        )

    # Inputs

    def _vector(self, msg: JointState) -> np.ndarray | None:
        positions = dict(zip(msg.name, msg.position, strict=False))
        try:
            return self._chain.vector(positions)
        except KeyError:
            return None

    def _on_goal(self, msg: JointState) -> None:
        self._goal = self._vector(msg)

    def _on_states(self, msg: JointState) -> None:
        self._measured = self._vector(msg)

    def _on_status(self, msg: ArmStatus) -> None:
        self._status = msg
        if not msg.armed:
            self._goal = None
        if self._queue and (not msg.armed or msg.faulted or msg.pose):
            # Torque off, a fault, or a pose move took over: stop streaming
            self._clear("stopped: " + ("pose move" if msg.pose else "torque off"))

    # Services

    def _on_jog(self, request: Jog.Request, response: Jog.Response):
        try:
            response.duration_s = float(self._plan(request))
        except (PlanError, ArmError) as exc:
            response.success = False
            response.message = str(exc)
        else:
            response.success = True
            response.message = f"moving ({response.duration_s:.1f} s)"
        return response

    def _plan(self, request: Jog.Request) -> float:
        s = self._status
        if s is None or not s.running:
            raise ArmError("no driver (arm_status)")
        if s.faulted:
            raise ArmError(f"fault: {s.error}")
        if not s.armed or self._goal is None:
            raise ArmError("torque is off: turn it on first")
        if s.pose:
            raise ArmError(f"moving to {s.pose}: wait for it")
        values = [*request.translation_m, *request.rotation_rad]
        if not all(isfinite(v) for v in values):
            raise PlanError("translation and rotation must be finite")
        start = self._queue[-1] if self._queue else self._goal  # encoder angles
        # Planned where the links are (with sag correction), sent as encoder angles
        actual = self._actual(start)
        translation, rotation = request.translation_m, request.rotation_rad
        if request.frame == "arm":
            # The tilt turns about the wrist (joint4): that joint alone
            frames = dict(self._chain.frames(actual))
            pivot = frames[self._wrist_link][:3, 3]
            translation, rotation = arm_frame_step(
                self._chain.forward(actual), translation, rotation, pivot
            )
        elif request.frame not in ("", "base"):
            raise PlanError(f"unknown frame {request.frame!r}: '', 'base' or 'arm'")
        try:
            plan = self._chain.plan_jog(
                actual, translation, rotation, self._linear, self._angular, self._rate_hz
            )
        except PlanError as exc:
            raise PlanError(with_hint(str(exc), request.translation_m, request.frame)) from exc
        waypoints = self._commanded_path(start, plan.waypoints)
        if self._collision is not None:
            # At the solved waypoints (the joints go straight between), and
            # the driver checks each command again
            keys = sorted({*range(IK_EVERY - 1, len(waypoints), IK_EVERY), len(waypoints) - 1})
            why = self._collision.check_path([start, *(waypoints[i] for i in keys)])
            if why:
                raise PlanError(with_hint(why, request.translation_m, request.frame))
        queued_s = (len(self._queue) + len(plan.waypoints)) / self._rate_hz
        if queued_s > MAX_QUEUE_S:
            raise ArmError(f"too many steps queued ({queued_s:.1f} s): wait or stop")
        self._queue.extend(waypoints)
        self._active.publish(Bool(data=True))
        return plan.duration_s

    def _actual(self, encoder: np.ndarray) -> np.ndarray:
        return encoder if self._sag is None else self._sag.actual(encoder)

    def _commanded_path(self, start: np.ndarray, path: list[np.ndarray]) -> list[np.ndarray]:
        """Encoder angles for each of ``path`` (actual angles), kept within the
        joint limits (the sag is a few degrees: at a limit the joint stops
        there). Solved at every IK_EVERY waypoints and the last, as the path
        (the sag changes slowly); in between, its change is spread evenly."""
        if self._sag is None:
            return list(path)
        keys = sorted({*range(IK_EVERY - 1, len(path), IK_EVERY), len(path) - 1})
        sag_before, guess, last = start - self._actual(start), start, -1
        out = []
        for key in keys:
            guess = self._sag.commanded(path[key], guess)
            sag = guess - path[key]
            for i in range(last + 1, key + 1):
                share = (i - last) / (key - last)
                q = path[i] + sag_before + (sag - sag_before) * share
                out.append(np.clip(q, self._chain.lower, self._chain.upper))
            sag_before, last = sag, key
        return out

    def _on_stop(self, _request, response: Trigger.Response):
        self._clear("stopped")
        response.success = True
        response.message = "stopped: holding"
        return response

    def _clear(self, why: str) -> None:
        if self._queue:
            self.get_logger().info(f"jog {why}")
        self._queue = []
        self._active.publish(Bool(data=False))

    # Output

    def _tick(self) -> None:
        if not self._queue:
            return
        q = self._queue.pop(0)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._chain.names)
        msg.position = [float(v) for v in q]
        self._command.publish(msg)
        if not self._queue:
            self._active.publish(Bool(data=False))

    def _publish_pose(self) -> None:
        if self._measured is None:
            return
        pose = self._chain.forward(self._actual(self._measured))
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        x, y, z = (float(v) for v in pose[:3, 3])
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        o = msg.pose.orientation
        o.x, o.y, o.z, o.w = quaternion(pose[:3, :3])
        self._pose.publish(msg)


def _interrupt(_signum, _frame) -> None:
    raise KeyboardInterrupt


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = None
    try:
        node = JogNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ArmError as exc:
        print(f"skydive_b601_jog: {exc}", file=sys.stderr)
        sys.exit(1)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
