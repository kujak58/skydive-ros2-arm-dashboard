"""ROS 2 driver for one reBot Arm B601-DM with its stock gripper: a thin layer
over ``skydive_b601.ArmRunner``.

The runner's thread is the only user of the bus. ROS callbacks only leave
commands in its mailbox and read its snapshots, so a slow subscriber or
service never stretches the control cycle.

The node starts without a bus when it has no port (parameter port, else the
one saved in port_file by the last connect): the dashboard then lists the
serial adapters and connects. Without a bus the arm services answer "not
connected" and only arm_status is published.

The gripper is one more joint of the YAML (``gripper``, rad of its motor, 0
closed), driven with a current limit (Damiao FORCE_POS).

Topics (relative, so the launch namespace separates arms):
  joint_states    sensor_msgs/JointState   rad, rad/s, effort = motor torque N m.
                  Also the URDF's finger joints (finger_left/right, m) computed
                  from the gripper, for robot_state_publisher
  joint_goal      sensor_msgs/JointState   rad: the goal being held (only while torque is on)
  arm_status      skydive_b601_interfaces/ArmStatus
  joint_command   sensor_msgs/JointState   in: rad. With names, any subset of
                  joints (the rest keep their goals); without names, every
                  joint in the YAML order. Out-of-range values are rejected,
                  not clamped. Without commands for command_timeout_s the arm
                  holds its last goal.
  gripper_command std_msgs/Float64         in: gripper opening, 0 closed .. 1 fully open
  /diagnostics    diagnostic_msgs/DiagnosticArray
Services:
  connect         skydive_b601_interfaces/Connect     open a serial port (or switch to
                  another one, or reconnect after a fault). Refused while torque is on
  disconnect      std_srvs/Trigger   close the bus. Refused while torque is on
  list_ports      skydive_b601_interfaces/ListPorts   serial adapters, the one in use
  enable_torque   std_srvs/Trigger   hold the measured pose, then torque on
  disable_torque  std_srvs/Trigger   the arm FALLS: move_to_pose rest first
  move_to_pose    skydive_b601_interfaces/MoveToPose
  gripper_open    std_srvs/Trigger   opening 1
  gripper_close   std_srvs/Trigger   opening 0 (squeezes with the YAML's force_ratio)
  gripper_set_zero std_srvs/Trigger  torque off only: the gripper reads 0 where it is now
                  (its offset_rad, kept in offsets_file; nothing is written to the
                  motor). Close the gripper fully by hand first
"""

import signal
import sys
import threading
from dataclasses import replace
from math import isnan, nan
from time import monotonic, sleep

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from skydive_b601_interfaces.msg import ArmStatus
from skydive_b601_interfaces.srv import Connect, ListPorts, MoveToPose
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from skydive_b601 import ArmConfig, ArmError, ArmRunner, ArmState, B601Arm
from skydive_b601.collision import CollisionModel, has_collision_shapes
from skydive_b601.kinematics import Chain
from skydive_b601.stabilize import WristStabilizer

from .conversions import Gripper, JointNames, RequestError, or_nan
from .ports import load_offsets, load_port, save_offsets, save_port, serial_ports

_STOP = {
    None: ArmStatus.STOP_NOT_APPLICABLE,
    True: ArmStatus.STOP_SENT,
    False: ArmStatus.STOP_FAILED,
}


def log(text: str) -> None:
    """For shutdown, when the ROS logger may already be gone."""
    print(f"skydive_b601_driver: {text}", file=sys.stderr, flush=True)


# The self-collision check is skipped for a command this close to the last
# one checked (every joint)
CHECK_SKIP_RAD = 0.03
# ... while the arm (measured) is this close to it
CHECK_NEAR_RAD = 0.15


class B601ArmNode(Node):
    def __init__(self, **kwargs):
        super().__init__("skydive_b601_driver", **kwargs)
        p = self._declare_parameters()
        if not p["config"]:
            raise ArmError("parameter 'config' is empty: give the arm YAML path")

        config = ArmConfig.load(p["config"])  # the port comes with each connect
        # Zeros set with SET ZERO HERE (gripper_set_zero), kept on this computer
        self._offsets_file = "" if p["mock"] else p["offsets_file"]
        self._offsets: dict[str, float] = {}
        try:
            self._offsets = load_offsets(self._offsets_file)
            config = config.with_offsets(self._offsets)
        except (ValueError, ArmError) as exc:
            self.get_logger().error(f"ignoring the saved zeros: {exc}")
            self._offsets = {}
        if self._offsets:
            self.get_logger().info(
                f"saved zeros (offset_rad) from {self._offsets_file}: {self._offsets}"
            )
        self._collision = None
        if p["urdf"] and has_collision_shapes(p["urdf"]):
            self._collision = CollisionModel.from_urdf(p["urdf"], config, sag=p["sag_correction"])
            self.get_logger().info(
                "self-collision check on (URDF); floor "
                + ("none" if config.floor_z_m is None else f"z {config.floor_z_m:g} m")
                + ("; where the arm sags to" if p["sag_correction"] else "")
            )
        else:
            self.get_logger().warning(
                "no self-collision check: no URDF with <collision> shapes (parameter 'urdf')"
            )
        self._stabilizer = None
        if p["wrist_stabilize"] and p["urdf"]:
            chain = Chain.from_urdf(p["urdf"], config)
            self._stabilizer = WristStabilizer.from_chain(chain)
            self.get_logger().info(
                f"wrist stabilizer on: {self._stabilizer.wrist} makes up for "
                + ", ".join(f"{n} ({s:+g})" for n, s in self._stabilizer.signs.items())
            )
        self._max_velocity = {j.name: j.max_velocity_rad_s for j in config.joints}
        if p["shutdown_pose"] and p["shutdown_pose"] not in config.poses:
            raise ArmError(
                f"shutdown_pose {p['shutdown_pose']!r} is not in the YAML's poses "
                f"{sorted(config.poses)}"
            )
        self._mock_positions = None
        if p["mock"]:
            start = p["mock_start_pose"]
            if start and start not in config.poses:
                raise ArmError(f"mock_start_pose {start!r} is not in the YAML's poses")
            if start:
                pose = config.poses[start]
                # Joints the pose leaves out (the gripper) start at 0
                self._mock_positions = {
                    j.name: j.to_motor(pose[j.name]) for j in config.joints if j.name in pose
                }
        self._config = config
        self._mock = p["mock"]
        self._port_file = p["port_file"]
        self._rate_hz = p["rate_hz"]
        self._command_timeout_s = p["command_timeout_s"]
        self._names = JointNames(config.joint_names)
        self._gripper = None
        if p["gripper_joint"]:
            name = p["gripper_joint"]
            if name not in config.force_pos_joints:
                raise ArmError(
                    f"gripper_joint {name!r} is not a force_pos joint of the YAML "
                    f"(force_pos joints: {list(config.force_pos_joints)}); '' for none"
                )
            if len(p["finger_joints"]) > 2:
                raise ArmError(
                    f"finger_joints: up to 2 names (+opening, -opening), got {p['finger_joints']}"
                )
            joint = config.joint(name)
            self._gripper = Gripper(
                name, joint.lower_rad, joint.upper_rad, p["finger_joints"], p["finger_travel_m"]
            )
        self._frame_id = p["frame_id"]
        self._shutdown_pose = p["shutdown_pose"]
        self._shutdown_timeout_s = p["shutdown_timeout_s"]
        self._rejected = 0
        self._last_rejection = ""
        self._last_state: ArmState | None = None
        self._logged_error = ""
        # The bus: both None while not connected. Only the executor's thread
        # (callbacks, timers) changes them.
        self._arm: B601Arm | None = None
        self._runner: ArmRunner | None = None
        self._port = ""

        # ROS first: creating publishers and services holds the GIL for a
        # while on a Jetson, which paused a running loop (2026-12-09).
        self._setup_ros(p)
        port = "mock" if self._mock else p["port"] or load_port(self._port_file)
        if not port:
            self.get_logger().warning(
                "no port yet: choose the arm's serial adapter in the dashboard (SETTINGS), "
                "or start with port:=/dev/serial/by-id/..."
            )
        else:
            try:
                self._connect(port)
                if p["enable_torque_on_start"]:
                    self._runner.enable_torque()
            except Exception as exc:  # the node stays up: connect again from the dashboard
                self.get_logger().error(f"{port}: {exc}")
        self._publish_status()

    # Connection

    def _connect(self, port: str) -> None:
        """Close the bus in use, then open ``port`` and start the control loop.
        Refused while torque is on (closing the bus drops the arm)."""
        self._check_torque_off("connecting")
        self._disconnect()
        config = replace(self._config, port=port)
        bus = None
        if self._mock:
            from skydive_b601.motors.mock import MockBus

            bus = MockBus(config, positions=self._mock_positions)
        arm = B601Arm(config, bus=bus)
        arm.connect()
        check = None
        if self._collision is not None:
            model, speeds = self._collision, self._max_velocity
            checked: dict[str, float] = {}

            def check(start, goal):
                # A goal within CHECK_SKIP_RAD of the last one checked is let
                # through while the arm is near that one too (not after a pose
                # move took it elsewhere): the jog sends one every 20 ms, each a
                # little further, and a check took 8 to 15 ms of the control
                # loop's Python time on a busy Jetson.
                if (
                    checked
                    and all(abs(v - checked.get(n, v)) <= CHECK_SKIP_RAD for n, v in goal.items())
                    and all(abs(v - checked.get(n, v)) <= CHECK_NEAR_RAD for n, v in start.items())
                ):
                    return None
                why = model.check_motion(start, goal, speeds)
                if why is None:
                    checked.clear()
                    checked.update(goal)
                return why

        runner = ArmRunner(
            arm,
            rate_hz=self._rate_hz,
            command_timeout_s=self._command_timeout_s,
            motion_check=check,
            goal_filter=self._stabilizer,
        )
        try:
            runner.start()
        except BaseException:
            arm.disconnect()
            raise
        self._arm, self._runner, self._port = arm, runner, port
        if not self._mock:
            try:
                save_port(self._port_file, port)
            except OSError as exc:
                self.get_logger().warning(f"could not save the port to {self._port_file}: {exc}")
        self.get_logger().info(
            f"{config.name or 'arm'} on {port}: {len(self._names.arm)} joints at "
            f"{self._rate_hz:g} Hz, torque off"
        )

    def _disconnect(self) -> None:
        """Stop the loop and close the bus (torque off). Nothing without a bus."""
        runner, arm = self._runner, self._arm
        self._runner = self._arm = None
        self._port = ""
        self._last_state = None
        self._logged_error = ""
        if runner is None:
            return
        try:
            runner.stop()
        finally:
            arm.disconnect()

    def _check_torque_off(self, doing: str) -> None:
        if self._runner is not None and self._runner.status().armed:
            raise RequestError(
                f"torque is on: move to REST and turn torque off before {doing} "
                "(the arm would fall)"
            )

    def _require_runner(self) -> ArmRunner:
        if self._runner is None:
            raise RequestError("not connected: choose the arm's serial port in SETTINGS")
        return self._runner

    def _setup_ros(self, p: dict) -> None:
        status_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._joint_states = self.create_publisher(JointState, "joint_states", 10)
        self._joint_goal = self.create_publisher(JointState, "joint_goal", 10)
        self._status = self.create_publisher(ArmStatus, "arm_status", status_qos)
        self._diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_subscription(JointState, "joint_command", self._on_command, 1)
        self.create_service(Connect, "connect", self._on_connect)
        self.create_service(Trigger, "disconnect", self._on_disconnect)
        self.create_service(ListPorts, "list_ports", self._on_list_ports)
        self.create_service(Trigger, "enable_torque", self._on_enable)
        self.create_service(Trigger, "disable_torque", self._on_disable)
        self.create_service(MoveToPose, "move_to_pose", self._on_move_to_pose)
        if self._gripper is not None:
            self.create_subscription(Float64, "gripper_command", self._on_gripper_command, 1)
            self.create_service(Trigger, "gripper_open", self._on_gripper_open)
            self.create_service(Trigger, "gripper_close", self._on_gripper_close)
            self.create_service(Trigger, "gripper_set_zero", self._on_gripper_set_zero)
        self.create_timer(1.0 / p["publish_rate_hz"], self._publish_state)
        self.create_timer(1.0 / p["status_rate_hz"], self._publish_status)
        self.create_timer(1.0, self._publish_diagnostics)

    def _declare_parameters(self) -> dict:
        defaults = {
            "config": "",
            # Seeed's URDF: commands that make its collision shapes touch are refused
            "urdf": "",
            # The self-collision check where the B601-DM sags to (skydive_b601.sag)
            "sag_correction": False,
            # joint4 follows how far joint2 and joint3 are behind (measured),
            # keeping the gripper's pitch while they move (needs the URDF)
            "wrist_stabilize": True,
            "port": "",  # "" = the one in port_file, else wait for the dashboard
            "port_file": "",  # the last port connected is kept here ("" = not kept)
            # Zeros set with gripper_set_zero (JSON {joint: offset_rad}); "" = not kept
            "offsets_file": "",
            "mock": False,
            "frame_id": "",
            "rate_hz": 100.0,
            "command_timeout_s": 0.2,
            "publish_rate_hz": 100.0,
            "status_rate_hz": 10.0,
            "enable_torque_on_start": False,
            "shutdown_pose": "rest",
            "shutdown_timeout_s": 20.0,
            "mock_start_pose": "",  # mock only: the simulated arm starts in this YAML pose
            # The YAML's force_pos joint that is the gripper; "" for none
            "gripper_joint": "gripper",
            # URDF finger joints published from the gripper: +opening, -opening (m)
            "finger_joints": ["finger_left", "finger_right"],
            "finger_travel_m": 0.0375,  # finger_left at full opening: jaw ~75 mm (measured)
        }
        return {name: self.declare_parameter(name, value).value for name, value in defaults.items()}

    def close(self) -> None:
        """Optionally move to shutdown_pose, then torque off, stop and close the bus.

        From here on Ctrl-C / SIGTERM never raise: the first one skips the
        move, so torque off and closing the bus always run.
        """
        skip = threading.Event()
        previous = {}
        if threading.current_thread() is threading.main_thread():
            for sig in (signal.SIGINT, signal.SIGTERM):
                previous[sig] = signal.signal(sig, lambda *_: skip.set())
        had_bus = self._runner is not None
        try:
            self._park(skip)
        finally:
            try:
                self._disconnect()
            finally:
                for sig, handler in previous.items():
                    signal.signal(sig, handler)
        log("torque off, bus closed" if had_bus else "no bus was open")

    def _park(self, skip: threading.Event) -> None:
        if self._runner is None:
            return
        status = self._runner.status()
        if not (self._shutdown_pose and status.running and status.armed):
            return
        try:
            duration = self._runner.move_to_pose(self._shutdown_pose)
        except ArmError as exc:
            log(f"could not move to {self._shutdown_pose}: {exc}")
            return
        log(f"moving to {self._shutdown_pose} ({duration:.1f} s; Ctrl-C again to skip)")
        deadline = monotonic() + min(self._shutdown_timeout_s, duration + 2.0)
        while monotonic() < deadline and not skip.is_set():
            s = self._runner.status()
            if not s.running or s.pose is None:
                break
            sleep(0.02)
        if skip.is_set():
            log(f"move to {self._shutdown_pose} skipped")
        else:
            skip.wait(0.5)  # let the joints settle on the last goal

    # Commands and services

    def _on_command(self, msg: JointState) -> None:
        try:
            self._require_runner().submit_command(self._names.command(msg.name, msg.position))
        except (ArmError, RequestError) as exc:
            self._rejected += 1
            self._last_rejection = str(exc)
            self.get_logger().warning(f"joint_command rejected: {exc}", throttle_duration_sec=1.0)

    def _on_gripper_command(self, msg: Float64) -> None:
        try:
            self._require_runner().submit_command(self._gripper.command(msg.data))
        except (ArmError, RequestError) as exc:
            self._rejected += 1
            self._last_rejection = str(exc)
            self.get_logger().warning(f"gripper_command rejected: {exc}", throttle_duration_sec=1.0)

    def _on_gripper_open(self, _request, response: Trigger.Response):
        return self._trigger(lambda: self._send_gripper(1.0), "gripper opening", response)

    def _on_gripper_close(self, _request, response: Trigger.Response):
        return self._trigger(lambda: self._send_gripper(0.0), "gripper closing", response)

    def _on_gripper_set_zero(self, _request, response: Trigger.Response):
        try:
            self._check_torque_off("setting the zero")
            name = self._gripper.name
            before, offset = self._require_runner().set_zero(name)
        except (ArmError, RequestError) as exc:
            response.success = False
            response.message = str(exc) or type(exc).__name__
        else:
            # Kept for the next connect and the next start
            self._config = self._config.with_offsets({name: offset})
            self._offsets = {**self._offsets, name: offset}
            kept = "not kept after a restart (no offsets_file)"
            if self._offsets_file:
                try:
                    save_offsets(self._offsets_file, self._offsets)
                    kept = f"kept in {self._offsets_file}"
                except OSError as exc:
                    kept = f"NOT kept: cannot write {self._offsets_file}: {exc}"
            response.success = True
            response.message = (
                f"gripper zero set here (read {before:+.3f} rad before; "
                f"offset {offset:+.3f} rad of the motor, {kept})"
            )
            self.get_logger().info(response.message)
        self._publish_status()
        return response

    def _send_gripper(self, opening: float) -> None:
        self._require_runner().submit_command(self._gripper.command(opening))

    def _on_enable(self, _request, response: Trigger.Response):
        return self._trigger(lambda: self._require_runner().enable_torque(), "torque on", response)

    def _on_disable(self, _request, response: Trigger.Response):
        return self._trigger(
            lambda: self._require_runner().disable_torque(), "torque off", response
        )

    def _on_connect(self, request: Connect.Request, response: Connect.Response):
        port = request.port.strip() or self._port or load_port(self._port_file)
        if self._mock:
            port = port or "mock"
        if not port:
            response.success = False
            response.message = "no port: choose one (list_ports)"
            return response
        try:
            self._connect(port)
        except Exception as exc:  # a bad port must not take the node down
            response.success = False
            response.message = f"{port}: {exc or type(exc).__name__}"
            self.get_logger().warning(f"connect failed: {response.message}")
        else:
            response.success = True
            response.message = f"connected on {port}"
        self._publish_status()
        return response

    def _on_disconnect(self, _request, response: Trigger.Response):
        def disconnect():
            self._check_torque_off("disconnecting")
            self._disconnect()

        return self._trigger(disconnect, "disconnected", response)

    def _on_list_ports(self, _request, response: ListPorts.Response):
        response.ports = ["mock"] if self._mock else serial_ports()
        response.current = self._port
        response.saved = "" if self._mock else load_port(self._port_file)
        return response

    def _trigger(self, operation, done: str, response: Trigger.Response):
        try:
            operation()
        except (ArmError, RequestError) as exc:
            response.success = False
            response.message = str(exc) or type(exc).__name__
        else:
            response.success = True
            response.message = done
            self.get_logger().info(done)
        self._publish_status()
        return response

    def _on_move_to_pose(self, request: MoveToPose.Request, response: MoveToPose.Response):
        try:
            speed = request.speed_rad_s if request.speed_rad_s > 0 else None
            # A float: an int (no move, already there) aborts the whole node
            response.duration_s = float(self._require_runner().move_to_pose(request.pose, speed))
        except (ArmError, RequestError) as exc:
            response.success = False
            response.message = str(exc)
        else:
            response.success = True
            response.message = f"moving to {request.pose} ({response.duration_s:.1f} s)"
            self.get_logger().info(response.message)
        self._publish_status()
        return response

    # Publishing

    def _stamp(self, timestamp_s: float):
        """Host monotonic time of a state -> ROS time, using the current offset."""
        age_ns = max(0, int((monotonic() - timestamp_s) * 1e9))
        return (self.get_clock().now() - Duration(nanoseconds=age_ns)).to_msg()

    def _publish_state(self) -> None:
        if self._runner is None:
            return
        state = self._runner.latest_state()
        if state is None or state is self._last_state:
            return
        self._last_state = state
        joints = [state.joints[name] for name in self._names.arm]
        msg = JointState()
        msg.header.stamp = self._stamp(state.timestamp_s)
        msg.header.frame_id = self._frame_id
        msg.name = list(self._names.arm)
        msg.position = [j.position_rad for j in joints]
        msg.velocity = [j.velocity_rad_s for j in joints]
        msg.effort = [j.torque_nm for j in joints]
        if self._gripper is not None and self._gripper.finger_joints:
            g = state.joints[self._gripper.name]
            for name, position, velocity in self._gripper.fingers(g.position_rad, g.velocity_rad_s):
                msg.name.append(name)
                msg.position.append(position)
                msg.velocity.append(velocity)
                msg.effort.append(g.torque_nm)
        self._joint_states.publish(msg)
        goal = self._runner.goal()
        if goal is not None:
            g = JointState()
            g.header = msg.header
            g.name = msg.name
            g.position = [goal[name] for name in self._names.arm]
            self._joint_goal.publish(g)

    def _publish_status(self) -> None:
        msg = ArmStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.rejected_commands = self._rejected
        msg.last_rejection = self._last_rejection
        if self._runner is None:
            msg.stop = ArmStatus.STOP_NOT_APPLICABLE
            msg.last_command_age_s = msg.last_cycle_s = msg.max_cycle_s = nan
            self._status.publish(msg)
            return
        s = self._runner.status()
        msg.connected = True
        msg.port = self._port
        msg.running = s.running
        msg.armed = s.armed
        msg.faulted = s.faulted
        msg.error = s.error or ""
        msg.stop = _STOP[s.stop_sent]
        msg.command_timed_out = s.command_timed_out
        msg.last_command_age_s = or_nan(s.last_command_age_s)
        msg.warnings = list(s.warnings)
        msg.rejected_commands = self._rejected + s.late_rejections
        msg.last_rejection = self._last_rejection or s.last_late_rejection or ""
        msg.pose = s.pose or ""
        msg.cycles = s.cycles
        msg.overruns = s.overruns
        msg.last_cycle_s = or_nan(s.last_cycle_s)
        msg.max_cycle_s = or_nan(s.max_cycle_s)
        self._status.publish(msg)
        if s.error and s.error != self._logged_error:
            self._logged_error = s.error
            off = (
                "torque off FAILED on some motor: cut the power"
                if s.stop_sent is False
                else "torque is off"
            )
            self.get_logger().error(
                f"control loop stopped: {s.error}; {off}. Connect again (SETTINGS) to continue"
            )

    def _publish_diagnostics(self) -> None:
        status = DiagnosticStatus()
        status.name = f"{self.get_fully_qualified_name()}: arm"
        status.hardware_id = self._config.name or self._port or "b601-arm"
        array = DiagnosticArray()
        array.status = [status]
        if self._runner is None:
            status.level = DiagnosticStatus.WARN
            status.message = "not connected: choose the serial port"
            array.header.stamp = self.get_clock().now().to_msg()
            self._diagnostics.publish(array)
            return
        s = self._runner.status()
        if s.faulted or not s.running:
            status.level = DiagnosticStatus.ERROR
            status.message = s.error or "control loop stopped"
        elif s.warnings:
            status.level = DiagnosticStatus.WARN
            status.message = "; ".join(s.warnings)
        elif s.command_timed_out:
            status.level = DiagnosticStatus.WARN
            status.message = "command timeout (holding)"
        else:
            status.level = DiagnosticStatus.OK
            status.message = "armed" if s.armed else "torque off"

        def kv(key: str, value) -> KeyValue:
            return KeyValue(key=key, value=str(value))

        values = [
            kv("armed", s.armed),
            kv("cycles", s.cycles),
            kv("overruns", s.overruns),
            kv("rejected commands", self._rejected),
        ]
        if s.max_cycle_s is not None and not isnan(s.max_cycle_s):
            values.append(kv("max cycle ms", f"{s.max_cycle_s * 1000:.1f}"))
        state = self._runner.latest_state()
        if state is not None:
            for name in self._names.arm:
                joint = state.joints[name]
                values.append(kv(f"{name} temperature C", f"{joint.temperature_c:.0f}"))
                values.append(kv(f"{name} torque Nm", f"{joint.torque_nm:.2f}"))
        status.values = values
        array.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics.publish(array)


# The bus loop (ArmRunner thread) and the ROS callbacks share one GIL: a short
# switch interval keeps a busy callback from holding the
# loop past its 10 ms period.
GIL_SWITCH_INTERVAL_S = 0.0005


def _interrupt(_signum, _frame) -> None:
    """SIGINT and SIGTERM (e.g. from ros2 launch) shut down like Ctrl-C: park, then torque off."""
    raise KeyboardInterrupt


def main(args=None) -> None:
    sys.setswitchinterval(GIL_SWITCH_INTERVAL_S)
    # Ctrl-C raises KeyboardInterrupt in spin() (no rclpy handler), so it
    # cannot also land later inside close() or destroy_node(). SIGINT is set
    # explicitly: a node started in the background (`&`) inherits it ignored.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = None
    try:
        node = B601ArmNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ArmError as exc:
        print(f"skydive_b601_driver: {exc}", file=sys.stderr)
        sys.exit(1)
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
