# SPDX-License-Identifier: MIT
"""ROS-independent decision module: SLAM map + pose + goal -> next robot command (numpy + onnxruntime only).

Typical use (inside the ROS node written by the communication team)::

    from benny_nav.deploy import BennyDecider

    decider = BennyDecider()                       # loads models/policy.onnx, settings from config.py
    kind, value = decider.decide(grid, map_info, pose_xy_yaw, velocity, heading_yaw, goal_xy)
    # kind == "move"   -> publish Float32(value) on /robot_bridge/move   (metres)
    # kind == "rotate" -> publish Float32(value) on /robot_bridge/rotate (ROTATE_UNIT, sign per ROTATE_SIGN)
    # kind == "done"   -> goal reached, publish nothing

See DEPLOY.md (Polish) for the topic wiring and the call timing.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from . import config as default_config
from . import contract as C
from .obs_numpy import GridSpec, build_observation, map_to_arena_pose, map_to_arena_xy, resample_to_arena_grid

_AUTO = "auto"


@dataclass
class MapInfo:
    """``nav_msgs/OccupancyGrid.info`` essentials. ``origin_yaw`` from the origin quaternion (0 for slam_toolbox)."""

    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float = 0.0


@dataclass
class Decision:
    kind: str  # "move" | "rotate" | "done"
    value: float | None
    action_id: int | None = None  # 0 MOVE, 1 ROTATE_L, 2 ROTATE_R (None for "done")
    distance_to_goal: float = math.nan
    observation: np.ndarray | None = field(default=None, repr=False)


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


class BennyDecider:
    """Stateless apart from the last executed action (used as ``prev_action`` when not given explicitly)."""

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
        self.last_action: int | None = None

        import onnxruntime as ort  # imported here so that obs_numpy can be used without onnxruntime

        self._session = ort.InferenceSession(cfg["MODEL_PATH"], providers=["CPUExecutionProvider"])
        self._input_name = self._session.get_inputs()[0].name
        shape = self._session.get_inputs()[0].shape
        if isinstance(shape[-1], int) and shape[-1] != C.OBS_DIM:
            raise ValueError(f"model expects {shape[-1]} inputs, contract has {C.OBS_DIM}")

    # ------------------------------------------------------------------------------------------ API

    def reset(self) -> None:
        """Call when a new goal arrives (forgets the previous action)."""
        self.last_action = None

    def policy_action(self, obs: np.ndarray) -> int:
        """Deterministic policy action (argmax) for one observation vector."""
        out = self._session.run(None, {self._input_name: obs.reshape(1, -1).astype(np.float32)})[0]
        out = np.asarray(out).reshape(-1)
        if out.size == C.NUM_ACTIONS:  # logits
            return int(np.argmax(out))
        return int(round(float(out[0])))  # exported argmax index

    def decide(
        self,
        grid: np.ndarray,
        map_info: Any,
        pose_xy_yaw: Sequence[float],
        velocity: Sequence[float] = (0.0, 0.0),
        heading_yaw: float | None = None,
        goal_xy: Sequence[float] = (0.0, 0.0),
        prev_action: int | None | str = _AUTO,
    ) -> tuple[str, float | None]:
        """Next command. All poses in the SLAM MAP frame, yaw in radians CCW.

        Args:
            grid: (height, width) int8 occupancy grid (``OccupancyGrid.data`` reshaped, -1 / 0..100).
            map_info: ``MapInfo`` / dict / (resolution, origin_x, origin_y[, origin_yaw]).
            pose_xy_yaw: robot (x, y, yaw) from /robot_bridge/pose.
            velocity: (v [m/s], w [rad/s]) from /robot_bridge/velocity (~0, the robot is at rest).
            heading_yaw: yaw from /robot_bridge/heading if it is in the map frame, else None (pose yaw is used).
            goal_xy: goal (x, y) from /goal_pose.
            prev_action: previous action id, None for the first decision of a goal, "auto" = remembered last action.

        Returns:
            ("move", metres) | ("rotate", value in ROTATE_UNIT incl. ROTATE_SIGN) | ("done", None)
        """
        d = self.decide_verbose(grid, map_info, pose_xy_yaw, velocity, heading_yaw, goal_xy, prev_action)
        return d.kind, d.value

    def decide_verbose(self, grid, map_info, pose_xy_yaw, velocity=(0.0, 0.0), heading_yaw=None, goal_xy=(0.0, 0.0),
                       prev_action=_AUTO) -> Decision:
        cfg = self.cfg
        x, y, yaw = (float(v) for v in pose_xy_yaw)
        gx, gy = float(goal_xy[0]), float(goal_xy[1])
        dist = math.hypot(gx - x, gy - y)
        if dist < cfg["SUCCESS_RADIUS"]:
            self.last_action = None
            return Decision("done", None, None, dist)

        obs = self.observation(grid, map_info, pose_xy_yaw, velocity, heading_yaw, goal_xy, prev_action)
        a = self.policy_action(obs)
        self.last_action = a
        if a == C.ACTION_MOVE:
            return Decision("move", float(cfg["MOVE_STEP_M"]), a, dist, obs)
        sign = 1.0 if a == C.ACTION_ROTATE_L else -1.0
        return Decision("rotate", float(cfg["ROTATE_SIGN"] * sign * cfg["ROTATE_STEP"]), a, dist, obs)

    def observation(self, grid, map_info, pose_xy_yaw, velocity=(0.0, 0.0), heading_yaw=None, goal_xy=(0.0, 0.0),
                    prev_action=_AUTO) -> np.ndarray:
        """The (OBS_DIM,) policy input (arena mask + virtual LiDAR + normalisation), exposed for logging / tests."""
        cfg = self.cfg
        info = _as_map_info(map_info)
        g = np.asarray(grid)
        if g.ndim == 1:
            raise ValueError("grid must be 2-D (height, width); reshape OccupancyGrid.data first")
        canon = resample_to_arena_grid(
            g, info.resolution, info.origin_x, info.origin_y, info.origin_yaw,
            cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"], self.arena_yaw, self.spec,
        )
        ax, ay, ayaw = map_to_arena_pose(*(float(v) for v in pose_xy_yaw), cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"], self.arena_yaw)
        agx, agy = map_to_arena_xy(float(goal_xy[0]), float(goal_xy[1]), cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"], self.arena_yaw)
        hy = None if heading_yaw is None else float(heading_yaw) - self.arena_yaw
        prev = self.last_action if prev_action == _AUTO else prev_action
        return build_observation(canon, (ax, ay, ayaw), (agx, agy), tuple(velocity), hy, prev, self.spec)
