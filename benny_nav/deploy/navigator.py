"""ROS-independent navigation loop around ``BennyDecider``; ``ros_node.py`` only forwards messages to it.

Feed it with ``on_*`` / ``set_goal`` and call ``update(now)`` periodically; it returns the command to publish or None.
After each command it waits for the result and for a pose (and scan) newer than that result before deciding again.

Modes: ``auto``, ``step`` (each decision waits for ``approve()``) and ``dry_run`` (decisions are only logged; the
policy memory still advances, so they drift from what ``auto`` would do).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

import numpy as np

from . import contract as C
from .decider import BennyDecider, Decision, _as_map_info
from .obs_numpy import map_to_arena_pose, map_to_arena_xy, resample_to_arena_grid

MODES = ("auto", "step", "dry_run")

IDLE = "IDLE"
WAITING = "WAITING"
PENDING = "PENDING"
EXECUTING = "EXECUTING"
DONE = "DONE"
FAILED = "FAILED"


@dataclass
class Command:
    kind: str  # "rotate" | "move"
    value: float
    decision: Decision


class Navigator:
    def __init__(
        self,
        decider: BennyDecider,
        mode: str = "auto",
        max_decisions: int = 150,
        result_timeout: float = 25.0,
        scan_wait_timeout: float = 0.5,
        scan_max_age: float = 1.0,
        pose_max_age: float = 1.0,
        goal_margin: float = 0.15,
        log: Callable[[str, str], None] | None = None,
        on_abort: Callable[[str, bool], None] | None = None,
    ):
        """
        Args:
            scan_wait_timeout: [s] after a result, how long to wait for a newer scan before deciding without one.
            scan_max_age: [s] older scans are not used.
            pose_max_age: [s] older poses are not used.
            goal_margin: [m] required distance of a goal from the arena edge and from occupied cells.
            log: ``(level, message)``, level in "info" | "warn" | "error".
            on_abort: ``(reason, robot_busy)``; robot_busy means a command may still be executing on the robot.
        """
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}")
        self.decider = decider
        self.mode = mode
        self.max_decisions = int(max_decisions)
        self.result_timeout = float(result_timeout)
        self.scan_wait_timeout = float(scan_wait_timeout)
        self.scan_max_age = float(scan_max_age)
        self._scan_stale_warned = False
        self.pose_max_age = float(pose_max_age)
        self.goal_margin = float(goal_margin)
        self._log = log or (lambda level, msg: print(f"[{level}] {msg}"))
        self._on_abort = on_abort

        cfg = decider.cfg
        self._arena = (cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"], math.radians(cfg["ARENA_YAW_DEG"]))
        self._half = (cfg["ARENA_SIZE_X"] / 2.0, cfg["ARENA_SIZE_Y"] / 2.0)

        self.state = IDLE
        self.goal: tuple[float, float] | None = None
        self.decisions = 0
        self.last_error = ""
        self.pending: Decision | None = None
        self._approved = False
        self._queue: list[Command] = []

        self._map: tuple[np.ndarray, object, float] | None = None
        self._pose: tuple[float, float, float, float] | None = None
        self._scan: tuple[np.ndarray, float] | None = None
        self._vel = (0.0, 0.0)
        self._sent: tuple[Command, float] | None = None
        self._ready_since = 0.0
        self._dry_last_map_stamp = -math.inf

    def on_map(self, grid: np.ndarray, map_info, stamp: float) -> None:
        g = np.asarray(grid)
        if g.ndim != 2:
            raise ValueError("grid must be (height, width)")
        self._map = (g, _as_map_info(map_info), float(stamp))

    def on_pose(self, x: float, y: float, yaw: float, stamp: float) -> None:
        self._pose = (float(x), float(y), float(yaw), float(stamp))

    def on_scan(self, points_map: np.ndarray, stamp: float) -> None:
        self._scan = (np.asarray(points_map, dtype=np.float64).reshape(-1, 2), float(stamp))

    def on_velocity(self, v: float, w: float) -> None:
        self._vel = (float(v), float(w))

    def set_goal(self, x: float, y: float, now: float) -> str | None:
        """Returns None if the goal is accepted, else the reason for rejecting it."""
        problem = self.goal_problem(x, y)
        if problem:
            self._log("warn", f"goal ({x:+.2f}, {y:+.2f}) rejected: {problem}")
            return problem
        if self.state == EXECUTING:
            self._log("warn", "new goal while a command is executing: it is finished first")
        self.goal = (float(x), float(y))
        self.decider.reset()
        self.decisions = 0
        self.last_error = ""
        self.pending = None
        self._queue = []
        self._ready_since = float(now)
        self._dry_last_map_stamp = -math.inf
        if self.state != EXECUTING:
            self.state = WAITING
        self._log("info", f"new goal ({x:+.2f}, {y:+.2f}) [{self.mode}]")
        return None

    def on_result(self, ok: bool, message: str, now: float, command_type: str = "") -> None:
        """Results of command types other than move / rotate are ignored."""
        if command_type and command_type not in ("move", "rotate"):
            return
        if self.state != EXECUTING or self._sent is None:
            self._log("info", f"result '{message}' ignored (no command of ours in flight)")
            return
        cmd, _ = self._sent
        if command_type and command_type != cmd.kind:
            self._log("info", f"{command_type} result ignored (waiting for the {cmd.kind} result)")
            return
        self._sent = None
        if not ok:
            self._fail(f"{cmd.kind} {cmd.value:+.3g} failed: {message}", robot_busy=False)
            return
        if self.goal is None:
            self._queue = []
        self._ready_since = float(now)
        self.state = WAITING if self.goal is not None else IDLE

    def approve(self) -> bool:
        if self.state != PENDING:
            return False
        self._approved = True
        return True

    def stop(self, reason: str = "stopped by the operator") -> None:
        busy = self.state == EXECUTING
        self._fail(reason, robot_busy=busy)

    def update(self, now: float) -> Command | None:
        if self.state == EXECUTING:
            _, t_sent = self._sent
            if now - t_sent > self.result_timeout:
                self._fail(f"no result {self.result_timeout:.0f} s after the command (rejected by the bridge? "
                           "robot disconnected?)", robot_busy=True)
            return None
        if self.state == PENDING:
            if self._approved:
                self._approved = False
                return self._send_next(now)
            return None
        if self.state != WAITING:
            return None
        if self._queue:
            return self._send_queued_move(now)

        inputs = self._fresh_inputs(now)
        if inputs is None:
            return None
        grid, info, map_stamp, pose, scan = inputs

        ax, ay, _ = map_to_arena_pose(pose[0], pose[1], pose[2], *self._arena)
        if abs(ax) > self._half[0] or abs(ay) > self._half[1]:
            self._fail(f"robot left the arena (arena frame x {ax:+.2f}, y {ay:+.2f})", robot_busy=False)
            return None

        if self.mode == "dry_run":
            if map_stamp <= self._dry_last_map_stamp:
                return None
            self._dry_last_map_stamp = map_stamp
            d = self.decider.decide(grid, info, pose, self._vel, None, self.goal, scan)
            self._log("info", f"[dry_run] {self._describe(d, pose)}")
            return None

        if self.decisions >= self.max_decisions:
            self._fail(f"no success after {self.max_decisions} decisions", robot_busy=False)
            return None
        d = self.decider.decide(grid, info, pose, self._vel, None, self.goal, scan)
        if d.kind == "done":
            self._log("info", f"goal reached ({d.distance_to_goal:.2f} m) after {self.decisions} decisions")
            self.state = DONE
            return None
        self.decisions += 1
        if self.decider.blocked_streak >= self.decider.cfg["SAFETY_MAX_BLOCKED"]:
            self._fail(f"stuck: no move for {self.decider.blocked_streak} decisions in a row (safety filter / "
                       "obstacle too close / passage too narrow)", robot_busy=False)
            return None
        self._log("info", self._describe(d, pose))
        if d.kind == "wait":
            self._ready_since = float(now)
            return None
        self._queue = [Command(k, v, d) for k, v in d.commands]
        if self.mode == "step":
            self.pending = d
            self._approved = False
            self.state = PENDING
            self._log("info", "-> waiting for approval")
            return None
        return self._send_next(now)

    def goal_problem(self, x: float, y: float) -> str | None:
        gx, gy = map_to_arena_xy(float(x), float(y), *self._arena)
        mx, my = self._half[0] - self.goal_margin, self._half[1] - self.goal_margin
        if abs(gx) > mx or abs(gy) > my:
            return (f"outside the usable arena (arena frame x {gx:+.2f}, y {gy:+.2f}; allowed |x| <= {mx:.2f}, "
                    f"|y| <= {my:.2f} m)")
        if self._map is not None:
            grid, info, _ = self._map
            canon = resample_to_arena_grid(grid, info.resolution, info.origin_x, info.origin_y, info.origin_yaw,
                                           *self._arena, self.decider.spec)
            spec = self.decider.spec
            jj, ii = np.meshgrid(np.arange(spec.w), np.arange(spec.h))
            cx = spec.origin_x + (jj + 0.5) * spec.res
            cy = spec.origin_y + (ii + 0.5) * spec.res
            near = np.hypot(cx - gx, cy - gy) < self.goal_margin + spec.res / 2
            if np.any(canon[near] >= C.OCC_THRESHOLD):
                return f"closer than {self.goal_margin:.2f} m to an occupied map cell"
        return None

    def _send_queued_move(self, now: float) -> Command | None:
        if self._map is None or self._pose is None:
            return None
        x, y, yaw, p_stamp = self._pose
        if p_stamp <= self._ready_since:
            return None  # wait for a pose taken after the rotation
        cmd = self._queue[0]
        grid, info, _ = self._map
        move = self.decider.confirm_move(grid, info, (x, y, yaw), cmd.value, self._usable_scan(now))
        if move < cmd.value - 1e-9:
            self._log("info", f"safety filter after the rotation: move {cmd.value:.2f} -> {move:.2f} m")
        if move == 0.0:
            self._queue = []
            return None
        cmd.value = move
        return self._send_next(now)

    def _usable_scan(self, now: float):
        if self._scan is None:
            return None
        pts, s_stamp = self._scan
        if now - s_stamp > self.scan_max_age:
            if not self._scan_stale_warned:
                self._scan_stale_warned = True
                self._log("warn", f"no /scan for {now - s_stamp:.1f} s: deciding without the scan overlay")
            return None
        self._scan_stale_warned = False
        return pts

    def _fresh_inputs(self, now: float):
        if self._map is None or self._pose is None:
            return None
        x, y, yaw, p_stamp = self._pose
        if p_stamp <= self._ready_since or now - p_stamp > self.pose_max_age:
            return None
        if self._scan is not None:
            _, s_stamp = self._scan
            if s_stamp <= self._ready_since and now - self._ready_since < self.scan_wait_timeout:
                return None  # wait a little for a scan taken after the robot stopped
        grid, info, m_stamp = self._map
        return grid, info, m_stamp, (x, y, yaw), self._usable_scan(now)

    def _send_next(self, now: float) -> Command:
        cmd = self._queue.pop(0)
        self.pending = None
        self._sent = (cmd, float(now))
        self.state = EXECUTING
        return cmd

    def _fail(self, reason: str, robot_busy: bool) -> None:
        self.last_error = reason
        self.state = FAILED
        self.goal = None
        self.pending = None
        self._queue = []
        self._sent = None
        self._log("error", f"navigation stopped: {reason}")
        if self._on_abort is not None:
            self._on_abort(reason, robot_busy)

    def _describe(self, d: Decision, pose) -> str:
        if d.kind == "done":
            what = "done"
        elif d.kind == "wait":
            what = "wait (no command)"
        else:
            what = " + ".join(f"{k} {v:+.3g}" for k, v in d.commands)
        if d.shortened:
            what += f" (safety filter: move {d.requested_move_m:.2f} -> {d.move_m:.2f} m)"
        return (f"#{self.decisions} pose ({pose[0]:+.2f}, {pose[1]:+.2f}, {math.degrees(pose[2]):+.0f} deg), "
                f"goal {d.distance_to_goal:.2f} m -> {what}")
