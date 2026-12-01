# SPDX-License-Identifier: MIT
"""NumPy implementation of the policy observation (deployment side).

The training environment uses the batched torch twin in ``benny_nav/obs_torch.py``; ``tests/test_obs_equivalence.py``
checks that both produce the same observation for the same grid / pose / goal. Keep the two files in sync: same
operations, same order, float32 arithmetic.
"""

from __future__ import annotations

import math

import numpy as np

from . import contract as C

_F = np.float32


class GridSpec:
    """Geometry of the canonical arena grid for an arena of size (size_x, size_y); defaults = trained contract."""

    def __init__(self, size_x: float = C.ARENA_SIZE_X, size_y: float = C.ARENA_SIZE_Y):
        self.size_x = float(size_x)
        self.size_y = float(size_y)
        self.res = C.GRID_RES
        self.origin_x = -self.size_x / 2 - C.GRID_MARGIN
        self.origin_y = -self.size_y / 2 - C.GRID_MARGIN
        self.w = int(round((self.size_x + 2 * C.GRID_MARGIN) / C.GRID_RES))
        self.h = int(round((self.size_y + 2 * C.GRID_MARGIN) / C.GRID_RES))
        jj = np.arange(self.w, dtype=np.float64)
        ii = np.arange(self.h, dtype=np.float64)
        cx = self.origin_x + (jj + 0.5) * self.res
        cy = self.origin_y + (ii + 0.5) * self.res
        self.outside = (np.abs(cy) > self.size_y / 2)[:, None] | (np.abs(cx) > self.size_x / 2)[None, :]


DEFAULT_SPEC = GridSpec()


def _wrap_to_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ------------------------------------------------------------------------------------------------- arena mask


def arena_outside_mask(spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    """(H, W) bool: True for canonical cells whose centre lies outside the arena rectangle (the virtual wall)."""
    return spec.outside.copy()


def apply_arena_mask(grid: np.ndarray, spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    """Copy of the canonical grid with every cell outside the arena set to 100 (occupied)."""
    g = np.asarray(grid, dtype=np.int8).reshape(spec.h, spec.w).copy()
    g[spec.outside] = C.CELL_OCCUPIED
    return g


# ------------------------------------------------------------------------------------------------- frames


def map_to_arena_xy(x: float, y: float, arena_cx: float, arena_cy: float, arena_yaw: float) -> tuple[float, float]:
    """Map-frame point -> arena frame."""
    dx, dy = x - arena_cx, y - arena_cy
    c, s = math.cos(arena_yaw), math.sin(arena_yaw)
    return c * dx + s * dy, -s * dx + c * dy


def map_to_arena_pose(x: float, y: float, yaw: float, arena_cx: float, arena_cy: float, arena_yaw: float):
    ax, ay = map_to_arena_xy(x, y, arena_cx, arena_cy, arena_yaw)
    return ax, ay, _wrap_to_pi(yaw - arena_yaw)


def resample_to_arena_grid(
    grid: np.ndarray,
    resolution: float,
    origin_x: float,
    origin_y: float,
    origin_yaw: float = 0.0,
    arena_cx: float = 0.0,
    arena_cy: float = 0.0,
    arena_yaw: float = 0.0,
    spec: GridSpec = DEFAULT_SPEC,
) -> np.ndarray:
    """Nearest-neighbour resampling of a SLAM ``OccupancyGrid`` into the canonical arena grid.

    Args:
        grid: (height, width) int8 array, row-major like ``OccupancyGrid.data`` (row = y index, column = x index).
        resolution, origin_x, origin_y, origin_yaw: ``OccupancyGrid.info`` (origin = pose of cell (0, 0)'s corner).
        arena_cx, arena_cy, arena_yaw: arena rectangle centre / orientation in the map frame.

    Returns:
        (spec.h, spec.w) int8 canonical grid (NOT masked). Canonical cells outside the SLAM grid are -1 (unknown).
    """
    g = np.asarray(grid).astype(np.int8)
    h_s, w_s = g.shape
    jj = np.arange(spec.w, dtype=np.float64)
    ii = np.arange(spec.h, dtype=np.float64)
    ax = spec.origin_x + (jj[None, :] + 0.5) * spec.res  # (1, W)
    ay = spec.origin_y + (ii[:, None] + 0.5) * spec.res  # (H, 1)
    ca, sa = math.cos(arena_yaw), math.sin(arena_yaw)
    mx = arena_cx + ca * ax - sa * ay  # (H, W) map frame
    my = arena_cy + sa * ax + ca * ay
    co, so = math.cos(origin_yaw), math.sin(origin_yaw)
    gx = co * (mx - origin_x) + so * (my - origin_y)  # SLAM grid frame
    gy = -so * (mx - origin_x) + co * (my - origin_y)
    j_s = np.floor(gx / resolution).astype(np.int64)
    i_s = np.floor(gy / resolution).astype(np.int64)
    inside = (j_s >= 0) & (j_s < w_s) & (i_s >= 0) & (i_s < h_s)
    out = np.full((spec.h, spec.w), C.CELL_UNKNOWN, dtype=np.int8)
    out[inside] = g[i_s[inside], j_s[inside]]
    return out


# ------------------------------------------------------------------------------------------------- virtual LiDAR

_RAY_OFFSETS = (np.arange(C.NUM_RAYS, dtype=np.float32) * _F(C.RAY_SPACING_RAD)).astype(_F)
_RAY_S = (np.arange(1, C.RAY_NUM_SAMPLES + 1, dtype=np.float32) * _F(C.RAY_STEP)).astype(_F)


def virtual_lidar(masked_grid: np.ndarray, x: float, y: float, yaw: float, spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    """72 normalised ranges ray-marched on an arena-masked canonical grid from pose (x, y, yaw) in the arena frame.

    Ray k points at yaw + k * 5 deg (CCW). Sample points are RAY_STEP * (1..RAY_NUM_SAMPLES) from the robot; the range
    is the distance of the first sample in a cell with value >= OCC_THRESHOLD (or outside the grid), else RAY_D_MAX.
    """
    ang = _F(yaw) + _RAY_OFFSETS  # (R,)
    c = np.cos(ang).astype(_F)
    s = np.sin(ang).astype(_F)
    px = _F(x) + _RAY_S[None, :] * c[:, None]  # (R, S)
    py = _F(y) + _RAY_S[None, :] * s[:, None]
    j = np.floor((px - _F(spec.origin_x)) / _F(spec.res)).astype(np.int64)
    i = np.floor((py - _F(spec.origin_y)) / _F(spec.res)).astype(np.int64)
    inside = (j >= 0) & (j < spec.w) & (i >= 0) & (i < spec.h)
    flat = np.where(inside, i * spec.w + j, 0)
    vals = masked_grid.reshape(-1)[flat]
    occ = (~inside) | (vals >= C.OCC_THRESHOLD)
    first = np.argmax(occ, axis=1)
    any_hit = occ.any(axis=1)
    rng = np.where(any_hit, _RAY_S[first], _F(C.RAY_D_MAX)).astype(_F)
    return (rng / _F(C.RAY_D_MAX)).astype(_F)


# ------------------------------------------------------------------------------------------------- observation


def build_observation(
    grid: np.ndarray,
    pose: tuple[float, float, float],
    goal_xy: tuple[float, float],
    velocity: tuple[float, float] = (0.0, 0.0),
    heading_yaw: float | None = None,
    prev_action: int | None = None,
    spec: GridSpec = DEFAULT_SPEC,
) -> np.ndarray:
    """Policy observation (OBS_DIM,) float32. All poses in the ARENA frame.

    Args:
        grid: canonical (spec.h, spec.w) int8 grid, NOT masked (the arena mask is applied here).
        pose: robot (x, y, yaw) [m, m, rad].
        goal_xy: goal (x, y) [m].
        velocity: (v [m/s], w [rad/s CCW]).
        heading_yaw: yaw used for the heading feature (defaults to pose yaw).
        prev_action: previously executed action id (0/1/2) or None for the first decision.
    """
    x, y, yaw = (float(v) for v in pose)
    masked = apply_arena_mask(grid, spec)
    rays = virtual_lidar(masked, x, y, yaw, spec)

    dx = float(goal_xy[0]) - x
    dy = float(goal_xy[1]) - y
    dist = math.hypot(dx, dy)
    psi = _wrap_to_pi(math.atan2(dy, dx) - yaw)
    goal = np.array([min(dist / C.GOAL_DIST_SCALE, C.GOAL_DIST_CLIP), math.sin(psi), math.cos(psi)], dtype=_F)

    hy = yaw if heading_yaw is None else float(heading_yaw)
    heading = np.array([math.sin(hy), math.cos(hy)], dtype=_F)

    v, w = float(velocity[0]), float(velocity[1])
    vel = np.clip(np.array([v / C.V_NORM, w / C.W_NORM], dtype=_F), -C.VEL_CLIP, C.VEL_CLIP)

    prev = np.zeros(C.NUM_ACTIONS, dtype=_F)
    if prev_action is not None and 0 <= int(prev_action) < C.NUM_ACTIONS:
        prev[int(prev_action)] = 1.0

    obs = np.concatenate([rays, goal, heading, vel, prev]).astype(_F)
    assert obs.shape == (C.OBS_DIM,)
    return obs
