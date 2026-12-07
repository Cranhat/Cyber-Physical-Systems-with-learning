# SPDX-License-Identifier: MIT
"""NumPy observation builder (deployment). Must stay in sync with ``benny_nav/obs_torch.py``
(checked by ``tests/test_obs_equivalence.py``)."""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

from . import contract as C

_F = np.float32


class GridSpec:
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


def arena_outside_mask(spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    return spec.outside.copy()


def inflate_obstacles(grid: np.ndarray, spec: GridSpec = DEFAULT_SPEC, cells: int = C.INFLATE_CELLS) -> np.ndarray:
    """Copy with occupied cells inside the arena dilated by ``cells`` (square kernel)."""
    g = np.asarray(grid, dtype=np.int8).reshape(spec.h, spec.w).copy()
    if cells <= 0:
        return g
    occ = (g >= C.OCC_THRESHOLD) & ~spec.outside
    pad = np.pad(occ, cells, mode="constant", constant_values=False)
    dil = np.zeros_like(occ)
    for di in range(2 * cells + 1):
        for dj in range(2 * cells + 1):
            dil |= pad[di:di + spec.h, dj:dj + spec.w]
    g[dil] = C.CELL_OCCUPIED
    return g


def apply_arena_mask(grid: np.ndarray, spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    g = np.asarray(grid, dtype=np.int8).reshape(spec.h, spec.w).copy()
    g[spec.outside] = C.CELL_OCCUPIED
    return g


def overlay_points(grid: np.ndarray, xs: np.ndarray, ys: np.ndarray, spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    """Copy with the cells containing the arena-frame points marked occupied."""
    g = np.asarray(grid, dtype=np.int8).reshape(spec.h, spec.w).copy()
    xs = np.asarray(xs, dtype=np.float64).reshape(-1)
    ys = np.asarray(ys, dtype=np.float64).reshape(-1)
    j = np.floor((xs - spec.origin_x) / spec.res).astype(np.int64)
    i = np.floor((ys - spec.origin_y) / spec.res).astype(np.int64)
    ok = (j >= 0) & (j < spec.w) & (i >= 0) & (i < spec.h)
    g[i[ok], j[ok]] = C.CELL_OCCUPIED
    return g


def policy_grid(grid: np.ndarray, spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    return apply_arena_mask(inflate_obstacles(grid, spec), spec)


def map_to_arena_xy(x: float, y: float, arena_cx: float, arena_cy: float, arena_yaw: float) -> tuple[float, float]:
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
    """Nearest-neighbour resampling of an ``OccupancyGrid`` (height, width) into the canonical arena grid.

    Cells not covered by the SLAM grid are unknown. The result is not masked.
    """
    g = np.asarray(grid).astype(np.int8)
    h_s, w_s = g.shape
    jj = np.arange(spec.w, dtype=np.float64)
    ii = np.arange(spec.h, dtype=np.float64)
    ax = spec.origin_x + (jj[None, :] + 0.5) * spec.res
    ay = spec.origin_y + (ii[:, None] + 0.5) * spec.res
    ca, sa = math.cos(arena_yaw), math.sin(arena_yaw)
    mx = arena_cx + ca * ax - sa * ay
    my = arena_cy + sa * ax + ca * ay
    co, so = math.cos(origin_yaw), math.sin(origin_yaw)
    gx = co * (mx - origin_x) + so * (my - origin_y)
    gy = -so * (mx - origin_x) + co * (my - origin_y)
    j_s = np.floor(gx / resolution).astype(np.int64)
    i_s = np.floor(gy / resolution).astype(np.int64)
    inside = (j_s >= 0) & (j_s < w_s) & (i_s >= 0) & (i_s < h_s)
    out = np.full((spec.h, spec.w), C.CELL_UNKNOWN, dtype=np.int8)
    out[inside] = g[i_s[inside], j_s[inside]]
    return out


_RAY_OFFSETS = (np.arange(C.NUM_RAYS, dtype=np.float32) * _F(C.RAY_SPACING_RAD)).astype(_F)
_RAY_S = (np.arange(1, C.RAY_NUM_SAMPLES + 1, dtype=np.float32) * _F(C.RAY_STEP)).astype(_F)


def virtual_lidar(masked_grid: np.ndarray, x: float, y: float, yaw: float, spec: GridSpec = DEFAULT_SPEC) -> np.ndarray:
    """(NUM_RAYS,) normalised ranges ray-marched on a masked grid; outside the grid counts as a hit."""
    ang = _F(yaw) + _RAY_OFFSETS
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


def build_observation(
    grid: np.ndarray,
    pose: tuple[float, float, float],
    goal_xy: tuple[float, float],
    velocity: tuple[float, float] = (0.0, 0.0),
    heading_yaw: float | None = None,
    prev_action: Sequence[float] | None = None,
    spec: GridSpec = DEFAULT_SPEC,
) -> np.ndarray:
    """(OBS_DIM,) observation, arena frame. ``grid`` is not yet inflated / masked; ``prev_action`` is the executed
    (rotation [deg], move [m]) or None for the first decision."""
    x, y, yaw = (float(v) for v in pose)
    rays = virtual_lidar(policy_grid(grid, spec), x, y, yaw, spec)

    dx = float(goal_xy[0]) - x
    dy = float(goal_xy[1]) - y
    dist = math.hypot(dx, dy)
    psi = _wrap_to_pi(math.atan2(dy, dx) - yaw)
    goal = np.array([min(dist / C.GOAL_DIST_SCALE, C.GOAL_DIST_CLIP), math.sin(psi), math.cos(psi)], dtype=_F)

    hy = yaw if heading_yaw is None else float(heading_yaw)
    heading = np.array([math.sin(hy), math.cos(hy)], dtype=_F)

    v, w = float(velocity[0]), float(velocity[1])
    vel = np.clip(np.array([v / C.V_NORM, w / C.W_NORM], dtype=_F), -C.VEL_CLIP, C.VEL_CLIP)

    if prev_action is None:
        prev = np.zeros(C.ACTION_DIM, dtype=_F)
    else:
        prev = np.array([float(prev_action[0]) / C.ROTATE_MAX_DEG, float(prev_action[1]) / C.MOVE_MAX_M], dtype=_F)

    obs = np.concatenate([rays, goal, heading, vel, prev]).astype(_F)
    assert obs.shape == (C.OBS_DIM,)
    return obs
