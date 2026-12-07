# SPDX-License-Identifier: MIT
"""SLAM map + latest scan + pose + goal -> next robot commands.

The policy is recurrent: call ``decide`` exactly once per executed decision and ``reset`` for every new goal.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from . import config as default_config
from . import contract as C
from .obs_numpy import (
    GridSpec,
    build_observation,
    map_to_arena_pose,
    map_to_arena_xy,
    overlay_points,
    resample_to_arena_grid,
)

_AUTO = "auto"


@dataclass
class MapInfo:
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float = 0.0


@dataclass
class Decision:
    kind: str  # "go" | "wait" | "done"
    commands: list[tuple[str, float]] = field(default_factory=list)  # ("rotate", value) and/or ("move", metres)
    rotation_deg: float = 0.0  # CCW
    move_m: float = 0.0  # after the safety filter
    requested_move_m: float = 0.0
    distance_to_goal: float = math.nan
    observation: np.ndarray | None = field(default=None, repr=False)
    action: np.ndarray | None = field(default=None, repr=False)  # raw policy output

    @property
    def shortened(self) -> bool:
        return self.move_m < self.requested_move_m - 1e-9


def _as_map_info(map_info: Any) -> MapInfo:
    if isinstance(map_info, MapInfo):
        return map_info
    if isinstance(map_info, dict):
        return MapInfo(
            float(map_info["resolution"]),
            float(map_info["origin_x"]),
            float(map_info["origin_y"]),
            float(map_info.get("origin_yaw", 0.0)),
        )
    if isinstance(map_info, Sequence):
        vals = [float(v) for v in map_info]
        return MapInfo(*vals[:4]) if len(vals) >= 4 else MapInfo(vals[0], vals[1], vals[2], 0.0)
    raise TypeError("map_info must be MapInfo, dict or (resolution, origin_x, origin_y[, origin_yaw])")


def scan_to_points(ranges, angle_min: float, angle_increment: float, laser_x: float, laser_y: float,
                   laser_yaw: float, range_min: float = C.SCAN_MIN_RANGE, range_max: float = C.RAY_D_MAX) -> np.ndarray:
    """``LaserScan`` -> (K, 2) map-frame points of the valid returns; ``laser_*`` is the scan frame pose in the map."""
    r = np.asarray(ranges, dtype=np.float64).reshape(-1)
    a = laser_yaw + angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r >= max(range_min, C.SCAN_MIN_RANGE)) & (r <= range_max)
    return np.stack([laser_x + r[ok] * np.cos(a[ok]), laser_y + r[ok] * np.sin(a[ok])], axis=-1)


class BennyDecider:
    def __init__(self, model_path: str | None = None, **overrides: Any):
        cfg = {k: getattr(default_config, k) for k in dir(default_config) if k.isupper()}
        unknown = set(overrides) - set(cfg)
        if unknown:
            raise KeyError(f"unknown config keys: {sorted(unknown)}")
        cfg.update(overrides)
        if model_path is not None:
            cfg["MODEL_PATH"] = model_path
        if cfg["ROTATE_UNIT"] not in ("deg", "rad"):
            raise ValueError("ROTATE_UNIT must be 'deg' or 'rad'")
        if cfg["ROTATE_SIGN"] not in (1, -1):
            raise ValueError("ROTATE_SIGN must be +1 or -1")
        self.cfg = cfg
        self.spec = GridSpec(cfg["ARENA_SIZE_X"], cfg["ARENA_SIZE_Y"])
        self.arena_yaw = math.radians(cfg["ARENA_YAW_DEG"])

        import onnxruntime as ort  # lazy: obs_numpy must work without onnxruntime

        self._session = ort.InferenceSession(cfg["MODEL_PATH"], providers=["CPUExecutionProvider"])
        inputs = self._session.get_inputs()
        self._input_name = inputs[0].name
        n_in = inputs[0].shape[-1]
        n_out = self._session.get_outputs()[0].shape[-1]
        if isinstance(n_in, int) and n_in != C.OBS_DIM:
            raise ValueError(f"model {cfg['MODEL_PATH']} expects {n_in} inputs, the contract has {C.OBS_DIM}: "
                             "the model and benny_nav/deploy/contract.py are from different versions")
        if isinstance(n_out, int) and n_out != C.ACTION_DIM:
            raise ValueError(f"model {cfg['MODEL_PATH']} outputs {n_out} values, expected {C.ACTION_DIM} (a_rot, a_move)")
        # recurrent models have a second input / output: the hidden state
        self._h_name = inputs[1].name if len(inputs) > 1 else None
        self._h_shape = tuple(d if isinstance(d, int) else 1 for d in inputs[1].shape) if self._h_name else None
        self.reset()

    def reset(self) -> None:
        self.hidden = np.zeros(self._h_shape, dtype=np.float32) if self._h_name else None
        self.prev_action: tuple[float, float] | None = None
        self.blocked_streak = 0

    @property
    def recurrent(self) -> bool:
        return self._h_name is not None

    def policy_output(self, obs: np.ndarray, advance: bool = True) -> np.ndarray:
        feed = {self._input_name: obs.reshape(1, -1).astype(np.float32)}
        if self._h_name:
            feed[self._h_name] = self.hidden
        outs = self._session.run(None, feed)
        if self._h_name and advance:
            self.hidden = np.asarray(outs[1], dtype=np.float32).reshape(self._h_shape)
        return np.asarray(outs[0], dtype=np.float32).reshape(-1)

    def rotate_value(self, deg: float) -> float:
        """Value for /robot_bridge/rotate for a CCW rotation of ``deg``."""
        v = deg if self.cfg["ROTATE_UNIT"] == "deg" else math.radians(deg)
        return float(self.cfg["ROTATE_SIGN"] * v)

    def decide(
        self,
        grid: np.ndarray,
        map_info: Any,
        pose_xy_yaw: Sequence[float],
        velocity: Sequence[float] = (0.0, 0.0),
        heading_yaw: float | None = None,
        goal_xy: Sequence[float] = (0.0, 0.0),
        scan_points: np.ndarray | None = None,
        prev_action: Sequence[float] | None | str = _AUTO,
    ) -> Decision:
        """Next decision. Everything in the SLAM map frame, yaw in radians CCW.

        ``grid`` is the (height, width) ``OccupancyGrid`` data. ``heading_yaw`` None = use the pose yaw.
        ``prev_action`` "auto" = what this decider returned last.
        """
        cfg = self.cfg
        x, y, yaw = (float(v) for v in pose_xy_yaw)
        gx, gy = float(goal_xy[0]), float(goal_xy[1])
        dist = math.hypot(gx - x, gy - y)
        if dist < cfg["SUCCESS_RADIUS"]:
            return Decision("done", distance_to_goal=dist)

        canon = self.canonical(grid, map_info, scan_points)
        obs = self._observation(canon, pose_xy_yaw, velocity, heading_yaw, goal_xy, prev_action)
        action = self.policy_output(obs)
        rot, move_req = C.action_to_command(float(action[0]), float(action[1]))
        move = move_req
        if move > 0.0 and cfg["SAFETY_FILTER"]:
            move = min(move, self.safe_distance(canon, (x, y, yaw + math.radians(rot))))
            if move < C.MOVE_MIN_M:
                move = 0.0
        moved = move > 0.0
        self.blocked_streak = 0 if moved else self.blocked_streak + 1
        self.prev_action = (rot, move)
        commands: list[tuple[str, float]] = []
        if rot != 0.0:
            commands.append(("rotate", self.rotate_value(rot)))
        if moved:
            commands.append(("move", float(move)))
        return Decision("go" if commands else "wait", commands, rot, move, move_req, dist, obs, action)

    def confirm_move(self, grid, map_info, pose_xy_yaw: Sequence[float], move_m: float, scan_points=None) -> float:
        """Re-run the safety filter from the pose reached after the rotation; returns the (possibly 0) move."""
        move = float(move_m)
        if move > 0.0 and self.cfg["SAFETY_FILTER"]:
            move = min(move, self.safe_distance(self.canonical(grid, map_info, scan_points), pose_xy_yaw))
            if move < C.MOVE_MIN_M:
                move = 0.0
        if self.prev_action is not None:
            self.prev_action = (self.prev_action[0], move)
        if move == 0.0 and move_m > 0.0:
            self.blocked_streak += 1
        return move

    def observation(self, grid, map_info, pose_xy_yaw, velocity=(0.0, 0.0), heading_yaw=None, goal_xy=(0.0, 0.0),
                    scan_points=None, prev_action=_AUTO) -> np.ndarray:
        return self._observation(self.canonical(grid, map_info, scan_points), pose_xy_yaw, velocity, heading_yaw,
                                 goal_xy, prev_action)

    def canonical(self, grid, map_info, scan_points=None) -> np.ndarray:
        """SLAM map resampled into the arena grid, plus the scan overlay."""
        cfg = self.cfg
        info = _as_map_info(map_info)
        g = np.asarray(grid)
        if g.ndim == 1:
            raise ValueError("grid must be 2-D (height, width); reshape OccupancyGrid.data first")
        canon = resample_to_arena_grid(
            g, info.resolution, info.origin_x, info.origin_y, info.origin_yaw,
            cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"], self.arena_yaw, self.spec,
        )
        if scan_points is not None and cfg["SCAN_OVERLAY"] and len(scan_points):
            pts = np.asarray(scan_points, dtype=np.float64).reshape(-1, 2)
            dx, dy = pts[:, 0] - cfg["ARENA_CENTER_X"], pts[:, 1] - cfg["ARENA_CENTER_Y"]
            c, s = math.cos(self.arena_yaw), math.sin(self.arena_yaw)
            canon = overlay_points(canon, c * dx + s * dy, -s * dx + c * dy, self.spec)
        return canon

    def safe_distance(self, canon: np.ndarray, pose_xy_yaw: Sequence[float]) -> float:
        """Longest forward move [m] that keeps SAFETY_RADIUS from occupied cells and stays inside the arena."""
        ax, ay, ayaw = self._arena_pose(pose_xy_yaw)
        c, s = math.cos(ayaw), math.sin(ayaw)
        limit = C.MOVE_MAX_M
        # 1.5 cm margin so a clipped move does not end on the line. Only the border the robot drives towards limits
        # the move, so a robot that overshot can still drive back in.
        hx = self.spec.size_x / 2 - C.ROBOT_RADIUS - 0.015
        hy = self.spec.size_y / 2 - C.ROBOT_RADIUS - 0.015
        for p, d, h in ((ax, c, hx), (ay, s, hy)):
            if abs(d) > 1e-9:
                t = ((h if d > 0 else -h) - p) / d
                limit = min(limit, max(t, 0.0))
        occ = (canon >= C.OCC_THRESHOLD) & ~self.spec.outside
        if occ.any():
            ii, jj = np.nonzero(occ)
            dx = self.spec.origin_x + (jj + 0.5) * self.spec.res - ax
            dy = self.spec.origin_y + (ii + 0.5) * self.spec.res - ay
            along = dx * c + dy * s
            lateral = -dx * s + dy * c
            r = self.cfg["SAFETY_RADIUS"]
            near = (along > 0.0) & (np.abs(lateral) < r)
            if near.any():
                # distance at which the centre comes within r of the cell
                reach = along[near] - np.sqrt(r * r - lateral[near] ** 2)
                limit = min(limit, float(reach.min()) - 1e-3)
        return max(0.0, limit)

    def obstacle_clearance(self, grid, map_info, xy: Sequence[float]) -> float:
        """Distance [m] from a map-frame point to the nearest occupied cell centre (inf if none)."""
        canon = self.canonical(grid, map_info)
        occ = (canon >= C.OCC_THRESHOLD) & ~self.spec.outside
        if not occ.any():
            return math.inf
        cfg = self.cfg
        px, py = map_to_arena_xy(float(xy[0]), float(xy[1]), cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"], self.arena_yaw)
        ii, jj = np.nonzero(occ)
        cx = self.spec.origin_x + (jj + 0.5) * self.spec.res
        cy = self.spec.origin_y + (ii + 0.5) * self.spec.res
        return float(np.min(np.hypot(cx - px, cy - py)))

    def _arena_pose(self, pose_xy_yaw):
        cfg = self.cfg
        return map_to_arena_pose(*(float(v) for v in pose_xy_yaw), cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"],
                                 self.arena_yaw)

    def _observation(self, canon, pose_xy_yaw, velocity, heading_yaw, goal_xy, prev_action) -> np.ndarray:
        cfg = self.cfg
        ax, ay, ayaw = self._arena_pose(pose_xy_yaw)
        agx, agy = map_to_arena_xy(float(goal_xy[0]), float(goal_xy[1]), cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"],
                                   self.arena_yaw)
        hy = None if heading_yaw is None else float(heading_yaw) - self.arena_yaw
        prev = self.prev_action if (isinstance(prev_action, str) and prev_action == _AUTO) else prev_action
        return build_observation(canon, (ax, ay, ayaw), (agx, agy), tuple(velocity), hy, prev, self.spec)
