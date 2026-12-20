"""``ArmRunner``: the control loop thread. While it runs, only it uses the bus.

Every cycle sends the goal (also when nothing changed: the motors answer each
goal with feedback) and then reads and checks the state. Callers leave
commands in a mailbox and read snapshots, so a slow caller never stretches a
cycle.

When commands stop for ``command_timeout_s``, the arm holds the last goal and
``status().command_timed_out`` turns on. Torque stays on: torque off would
drop the arm.
"""

from __future__ import annotations

import math
import threading
from collections.abc import Callable, Mapping, Sequence
from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from dataclasses import dataclass
from time import monotonic

from .arm import ArmState, B601Arm
from .errors import CommandError, StateError


@dataclass(frozen=True)
class RunnerStatus:
    running: bool
    armed: bool
    faulted: bool
    error: str | None  # why the loop stopped
    stop_sent: bool | None  # after a fault: torque off accepted by every motor
    command_timed_out: bool
    last_command_age_s: float | None
    pose: str | None  # the named pose being moved to
    late_rejections: int  # accepted commands dropped in the loop (see ArmRunner._cycle)
    last_late_rejection: str | None
    warnings: tuple[str, ...]
    cycles: int
    overruns: int
    last_cycle_s: float | None
    max_cycle_s: float | None


# pose_waypoints: a joint this close to its target needs no room made for it
SETTLED_RAD = 0.05


def pose_waypoints(
    start: Mapping[str, float],
    target: Mapping[str, float],
    stages: Sequence[tuple[str, ...] | Mapping[str, float | tuple[float, float]]] | None,
    speed_rad_s: float,
    pause_s: float = 0.0,
    joint_speeds: Mapping[str, float] | None = None,
) -> tuple[list[dict[str, float]], list[float]]:
    """The waypoints (the first is ``start``) and the time between each two of
    a staged move to ``target`` (ArmRunner.move_to_pose). A list stage moves
    its joints to the target; a map stage {joint: rad} moves its joints to
    those values (a (low, high) value: into that range, if not in it
    already), to make room for the next list stage, and is skipped when
    that stage has nothing to do (its joints within SETTLED_RAD of the
    target). Within a stage the joints arrive together and the farthest moves
    at ``speed_rad_s`` (or its own in ``joint_speeds``, e.g. the gripper's);
    ``pause_s`` between two stages that move."""
    speeds = joint_speeds or {}
    stages = list(stages or (tuple(target),))
    waypoints = [dict(start)]
    durations: list[float] = []
    for i, group in enumerate(stages):
        last = waypoints[-1]
        if isinstance(group, Mapping):
            following = next((g for g in stages[i + 1 :] if not isinstance(g, Mapping)), ())
            if all(abs(last[n] - target[n]) <= SETTLED_RAD for n in following):
                continue
            moves = {
                n: min(max(last[n], v[0]), v[1]) if isinstance(v, tuple) else v
                for n, v in group.items()
            }
        else:
            moves = {n: target[n] for n in group}
        duration = max(
            (abs(v - last[n]) / speeds.get(n, speed_rad_s) for n, v in moves.items()), default=0.0
        )
        if duration > 0:
            if durations and pause_s > 0:  # after a stage that moved
                waypoints.append(dict(last))
                durations.append(pause_s)
            waypoints.append({**last, **moves})
            durations.append(duration)
    return waypoints, durations


@dataclass
class _PoseMove:
    """Straight joint-space segments through ``waypoints`` (the first is the
    start), each taking its ``durations_s`` entry."""

    name: str
    waypoints: list[dict[str, float]]
    durations_s: list[float]
    started_s: float

    @property
    def duration_s(self) -> float:
        return float(sum(self.durations_s))  # 0.0, not 0, with nothing to move

    def goal(self, elapsed: float) -> dict[str, float] | None:
        """The goal ``elapsed`` s after the start; None once it is over."""
        for i, duration in enumerate(self.durations_s):
            if elapsed < duration:
                a, b = self.waypoints[i], self.waypoints[i + 1]
                ratio = elapsed / duration
                return {n: a[n] + (b[n] - a[n]) * ratio for n in b}
            elapsed -= duration
        return None


class ArmRunner:
    def __init__(
        self,
        arm: B601Arm,
        rate_hz: float = 100.0,
        command_timeout_s: float = 0.2,
        motion_check: Callable[[Mapping[str, float], Mapping[str, float]], str | None]
        | None = None,
        goal_filter: Callable[[Mapping[str, float], Mapping[str, float]], dict[str, float]]
        | None = None,
    ) -> None:
        """``motion_check(start, goal)``: why the motion from the measured
        positions to a commanded goal must not be made (e.g.
        CollisionModel.check_motion), or None. Pose moves are not checked.

        ``goal_filter(goal, measured)``: the goal to send each cycle, from the
        one held and the last measured positions (e.g. WristStabilizer); the
        goal held and reported stays the one given."""
        if not (math.isfinite(rate_hz) and rate_hz > 0):
            raise ValueError(f"rate_hz must be > 0, got {rate_hz!r}")
        if not (math.isfinite(command_timeout_s) and command_timeout_s > 0):
            raise ValueError(f"command_timeout_s must be > 0, got {command_timeout_s!r}")
        feedback_timeout = arm.config.feedback_timeout_s
        if 2.0 / rate_hz > feedback_timeout:
            raise ValueError(
                f"rate_hz {rate_hz:g}: a cycle ({1000 / rate_hz:.1f} ms) must be at most half "
                f"of feedback_timeout_s ({feedback_timeout * 1000:.0f} ms)"
            )
        self._arm = arm
        self._motion_check = motion_check
        self._goal_filter = goal_filter
        self._period_s = 1.0 / rate_hz
        self._timeout_s = command_timeout_s
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._requests: list[tuple[Callable[[], None], Future]] = []
        self._command: dict[str, float] | None = None
        self._pose: _PoseMove | None = None
        self._state: ArmState | None = None
        self._last_command_s: float | None = None
        self._timed_out = False
        self._error: str | None = None
        self._late_rejection: str | None = None
        self._late_rejections = 0
        self._cycles = 0
        self._overruns = 0
        self._last_cycle_s: float | None = None
        self._max_cycle_s: float | None = None

    def __enter__(self) -> ArmRunner:
        self.start()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.stop()

    # Life cycle

    def start(self) -> None:
        if self._thread is not None:
            raise StateError("runner already started")
        if not self._arm.connected:
            raise StateError("connect() the arm before starting the runner")
        self._state = self._arm.read_state()
        self._thread = threading.Thread(target=self._run, name="b601-arm-runner", daemon=True)
        self._thread.start()

    def stop(self, disable_torque: bool = True) -> None:
        """Stop the loop; then torque off (the arm falls) unless told not to."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
        if disable_torque and self._arm.connected and self._arm.armed:
            self._arm.disable_torque()

    def enable_torque(self, timeout_s: float = 5.0) -> None:
        self._call(self._do_enable, timeout_s)

    def disable_torque(self, timeout_s: float = 5.0) -> None:
        """Torque off. The arm falls: move it to rest first."""
        self._call(self._do_disable, timeout_s)

    def set_zero(self, name: str, timeout_s: float = 5.0) -> tuple[float, float]:
        """Torque off only: joint ``name`` reads 0 where it is now (its
        offset_rad becomes the motor angle; B601Arm.set_zero). Returns the
        position just before and the new offset_rad."""
        result = []
        self._call(lambda: result.append(self._arm.set_zero(name)), timeout_s)
        return result[0]

    # Commands

    def submit_command(self, positions: Mapping[str, float]) -> None:
        """Leave a goal (joint rad, any subset of joints) for the next cycle.

        Raises CommandError at once for unknown joints, non-finite values,
        values outside the limits or a motion that motion_check refuses;
        nothing is clamped. Cancels a pose move.
        """
        command = self._arm.check_command(positions)
        with self._lock:
            self._require_running()
            if self._command is None:
                raise CommandError("torque is off: enable torque before sending commands")
            held = dict(self._command)
            measured = self._state.positions if self._state is not None else {}
        if self._motion_check is not None:
            why = self._motion_check({**held, **measured}, {**held, **command})
            if why:
                raise CommandError(why)
        with self._lock:
            self._require_running()
            if self._command is None:
                raise CommandError("torque is off: enable torque before sending commands")
            self._command = {**self._command, **command}
            self._pose = None
            self._last_command_s = monotonic()
            self._timed_out = False

    def move_to_pose(self, name: str, speed_rad_s: float | None = None) -> float:
        """Start a joint-space move to a YAML pose; return its duration (s).

        The YAML's pose_stages for this pose move groups of joints one after
        the other, holding pose_stage_pause_s between two groups; without them
        every joint moves at once. A map stage {joint: rad} is a waypoint on
        the way, skipped when the next list stage has nothing to do. Within a group the
        joints arrive together and the farthest moves at ``speed_rad_s``
        (default: the YAML's pose_speed_rad_s). A command cancels the move.
        """
        poses = self._arm.config.poses
        if name not in poses:
            raise CommandError(f"no pose {name!r} (poses: {sorted(poses)})")
        speed = self._arm.config.pose_speed_rad_s if speed_rad_s is None else speed_rad_s
        if not (math.isfinite(speed) and speed > 0):
            raise CommandError(f"speed_rad_s must be > 0, got {speed!r}")
        target = poses[name]
        with self._lock:
            self._require_running()
            if self._command is None:
                raise CommandError("torque is off: enable torque before moving")
            config = self._arm.config
            # The gripper (force_pos) at its own speed: at the pose speed,
            # closing from fully open would take most of 10 s
            gripper_speeds = {j.name: j.max_velocity_rad_s for j in config.joints if j.uses_force}
            waypoints, durations = pose_waypoints(
                self._command, target, config.pose_stages.get(name), speed,
                config.pose_stage_pause_s, gripper_speeds,
            )  # fmt: skip
            self._pose = _PoseMove(name, waypoints, durations, monotonic())
            duration = self._pose.duration_s
            self._last_command_s = monotonic()
            self._timed_out = False
        return duration

    # Snapshots

    def goal(self) -> dict[str, float] | None:
        with self._lock:
            return None if self._command is None else dict(self._command)

    def latest_state(self) -> ArmState | None:
        with self._lock:
            return self._state

    def status(self) -> RunnerStatus:
        arm = self._arm
        with self._lock:
            now = monotonic()
            state = self._state
            return RunnerStatus(
                running=self._thread is not None and self._thread.is_alive(),
                armed=arm.armed,
                faulted=arm.faulted,
                error=arm.fault or self._error,
                stop_sent=arm.stop_sent,
                command_timed_out=self._timed_out,
                last_command_age_s=None
                if self._last_command_s is None
                else now - self._last_command_s,
                pose=None if self._pose is None else self._pose.name,
                late_rejections=self._late_rejections,
                last_late_rejection=self._late_rejection,
                warnings=() if state is None else state.warnings,
                cycles=self._cycles,
                overruns=self._overruns,
                last_cycle_s=self._last_cycle_s,
                max_cycle_s=self._max_cycle_s,
            )

    # Loop

    def _require_running(self) -> None:
        if self._thread is None or not self._thread.is_alive():
            detail = f": {self._error}" if self._error else ""
            raise StateError(f"runner is not running{detail}")

    def _call(self, operation: Callable[[], None], timeout_s: float) -> None:
        future: Future = Future()
        with self._lock:
            self._require_running()
            self._requests.append((operation, future))
        try:
            future.result(timeout=timeout_s)
        except FutureTimeout:
            if future.cancel():  # not started yet: it never will be
                raise StateError(f"timed out after {timeout_s:g} s; not done") from None
            raise StateError(
                f"still running after {timeout_s:g} s; see status() for the outcome"
            ) from None

    def _do_enable(self) -> None:
        self._arm.enable_torque()
        held = self._arm.goal
        with self._lock:
            self._command = held
            self._pose = None
            self._last_command_s = monotonic()
            self._timed_out = False

    def _do_disable(self) -> None:
        with self._lock:
            self._command = None
            self._pose = None
        self._arm.disable_torque()

    def _run(self) -> None:
        deadline = monotonic()
        try:
            while not self._stop.is_set():
                started = monotonic()
                self._cycle(started)
                elapsed = monotonic() - started
                deadline += self._period_s
                with self._lock:
                    self._cycles += 1
                    self._last_cycle_s = elapsed
                    self._max_cycle_s = max(self._max_cycle_s or 0.0, elapsed)
                    if monotonic() > deadline:
                        self._overruns += 1
                        deadline = monotonic()
                self._stop.wait(max(0.0, deadline - monotonic()))
        # The loop has no caller to raise to: keep the error for status().
        except BaseException as exc:  # noqa: BLE001
            reason = str(exc) or type(exc).__name__
            with self._lock:
                self._error = reason
                self._command = None
                self._pose = None
            # Never leave the motors holding a goal with nobody watching.
            self._arm.emergency_stop(f"control loop stopped: {reason}")
        finally:
            with self._lock:
                requests, self._requests = self._requests, []
            for _, future in requests:
                future.set_exception(StateError("runner stopped before the request ran"))

    def _next_goal(self, now: float) -> dict[str, float] | None:
        """The goal for this cycle. Call with the lock held."""
        pose = self._pose
        if pose is not None and self._command is not None:
            goal = pose.goal(now - pose.started_s)
            if goal is None:  # exactly the target: no rounding past a limit
                self._command = dict(pose.waypoints[-1])
                self._pose = None
            else:
                self._command = goal
        return self._command

    def _cycle(self, now: float) -> None:
        with self._lock:
            requests, self._requests = self._requests, []
        for operation, future in requests:
            if not future.set_running_or_notify_cancel():
                continue  # the caller gave up waiting
            try:
                operation()
            except BaseException as exc:
                future.set_exception(exc)
                if self._arm.faulted:
                    raise
            else:
                future.set_result(None)

        with self._lock:
            if (
                self._command is not None
                and self._pose is None
                and not self._timed_out
                and self._last_command_s is not None
                and now - self._last_command_s > self._timeout_s
            ):
                self._timed_out = True
            goal = self._next_goal(now)
        if goal is not None and self._arm.armed:
            state = self._state  # only this thread sets it
            if self._goal_filter is not None and state is not None:
                goal = self._goal_filter(goal, state.positions)
            try:
                self._arm.set_positions(goal)
            except CommandError as exc:
                # Valid when submitted, but the held goal moved meanwhile (a
                # joint coming back from outside its limits): drop it and hold.
                with self._lock:
                    self._command = self._arm.goal
                    self._pose = None
                    self._late_rejection = str(exc)
                    self._late_rejections += 1
                self._arm.hold()

        state = self._arm.read_state()
        with self._lock:
            self._state = state
