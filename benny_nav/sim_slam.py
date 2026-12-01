# SPDX-License-Identifier: MIT
"""GPU-vectorised geometry + SLAM-like occupancy mapping for the Benny navigation env (pure torch, no Isaac).

* Obstacles are oriented boxes (centre, half extents, yaw) in the arena frame, ``(N, B, ...)`` tensors with an
  ``active`` mask. Ray casting against them is analytic (slab method), so it is exact and cheap.
* ``SlamGridSim`` keeps one canonical occupancy grid per env (``int8``, ROS values -1 / 0 / 100) and integrates
  simulated LiDAR scans: rays are cast from the TRUE sensor pose against the TRUE boxes, but the measured end points
  are written into the grid using the BELIEVED (SLAM) pose, so localisation error smears / offsets the map the same
  way it does on the real robot. Imperfections: range noise, missed returns, spurious returns, occupied cells that are
  only cleared with some probability when seen free (log-odds inertia).
"""

from __future__ import annotations

import math

import torch

from .deploy import contract as C


# ----------------------------------------------------------------------------------------------- geometry


def ray_box_distance(
    origin: torch.Tensor,
    angles: torch.Tensor,
    box_c: torch.Tensor,
    box_h: torch.Tensor,
    box_yaw: torch.Tensor,
    box_active: torch.Tensor,
    max_range: float,
) -> torch.Tensor:
    """Distance along each ray to the first box (or ``max_range``).

    Args:
        origin: (N, 2) ray origins. angles: (N, R) absolute ray angles.
        box_c: (N, B, 2), box_h: (N, B, 2) half extents, box_yaw: (N, B), box_active: (N, B) bool.

    Returns:
        (N, R) distances, ``max_range`` for misses; 0 if the origin is inside a box.
    """
    cy, sy = torch.cos(box_yaw), torch.sin(box_yaw)  # (N, B)
    rel = origin.unsqueeze(1) - box_c  # (N, B, 2)
    # origin in box frame
    ox = (cy * rel[..., 0] + sy * rel[..., 1]).unsqueeze(1)  # (N, 1, B)
    oy = (-sy * rel[..., 0] + cy * rel[..., 1]).unsqueeze(1)
    ca, sa = torch.cos(angles).unsqueeze(-1), torch.sin(angles).unsqueeze(-1)  # (N, R, 1)
    cyb, syb = cy.unsqueeze(1), sy.unsqueeze(1)
    dx = cyb * ca + syb * sa  # (N, R, B) direction in box frame
    dy = -syb * ca + cyb * sa
    eps = 1e-9
    dx = torch.where(dx.abs() < eps, torch.full_like(dx, eps), dx)
    dy = torch.where(dy.abs() < eps, torch.full_like(dy, eps), dy)
    hx, hy = box_h[..., 0].unsqueeze(1), box_h[..., 1].unsqueeze(1)
    t1x, t2x = (-hx - ox) / dx, (hx - ox) / dx
    t1y, t2y = (-hy - oy) / dy, (hy - oy) / dy
    tmin = torch.maximum(torch.minimum(t1x, t2x), torch.minimum(t1y, t2y))
    tmax = torch.minimum(torch.maximum(t1x, t2x), torch.maximum(t1y, t2y))
    hit = (tmax >= tmin.clamp(min=0.0)) & box_active.unsqueeze(1)
    t = torch.where(hit, tmin.clamp(min=0.0), torch.full_like(tmin, max_range))
    return t.min(dim=-1).values.clamp(max=max_range)


def point_box_distance(p: torch.Tensor, box_c: torch.Tensor, box_h: torch.Tensor, box_yaw: torch.Tensor,
                       box_active: torch.Tensor, far: float = 10.0) -> torch.Tensor:
    """Distance from points (N, 2) or (N, K, 2) to the nearest active box surface (0 inside). Returns (N,) / (N, K)."""
    squeeze = p.dim() == 2
    if squeeze:
        p = p.unsqueeze(1)
    rel = p.unsqueeze(2) - box_c.unsqueeze(1)  # (N, K, B, 2)
    cy, sy = torch.cos(box_yaw).unsqueeze(1), torch.sin(box_yaw).unsqueeze(1)
    qx = (cy * rel[..., 0] + sy * rel[..., 1]).abs() - box_h[..., 0].unsqueeze(1)
    qy = (-sy * rel[..., 0] + cy * rel[..., 1]).abs() - box_h[..., 1].unsqueeze(1)
    d = torch.sqrt(qx.clamp(min=0.0) ** 2 + qy.clamp(min=0.0) ** 2)
    d = torch.where(box_active.unsqueeze(1), d, torch.full_like(d, far))
    d = d.min(dim=-1).values
    return d.squeeze(1) if squeeze else d


def boundary_distance(xy: torch.Tensor) -> torch.Tensor:
    """Distance from points (..., 2) to the arena boundary (negative outside)."""
    return torch.minimum(C.ARENA_SIZE_X / 2 - xy[..., 0].abs(), C.ARENA_SIZE_Y / 2 - xy[..., 1].abs())


def wrap_to_pi(a: torch.Tensor) -> torch.Tensor:
    return torch.atan2(torch.sin(a), torch.cos(a))


# ----------------------------------------------------------------------------------------------- SLAM grid


class SlamGridSim:
    """Per-env canonical occupancy grids revealed by simulated scans."""

    def __init__(
        self,
        num_envs: int,
        device: torch.device | str,
        num_rays: int = 180,
        max_range: float = 2.6,
        sample_step: float = 0.04,
    ):
        self.n = num_envs
        self.device = device
        self.hw = C.GRID_H * C.GRID_W
        # one extra dummy cell at the end absorbs masked writes (no boolean indexing / host sync needed)
        self._storage = torch.full((num_envs * self.hw + 1,), C.CELL_UNKNOWN, dtype=torch.int8, device=device)
        self.grid = self._storage[:-1].view(num_envs, C.GRID_H, C.GRID_W)
        self.dummy = num_envs * self.hw
        self.num_rays = num_rays
        self.max_range = max_range
        self.ray_offsets = torch.arange(num_rays, dtype=torch.float32, device=device) * (2 * math.pi / num_rays)
        k = int(math.ceil(max_range / sample_step))
        self.sample_step = sample_step
        self.s = torch.arange(0, k, dtype=torch.float32, device=device) * sample_step

    def clear(self, env_ids: torch.Tensor) -> None:
        self.grid[env_ids] = C.CELL_UNKNOWN

    def _cell_index(self, env_ids: torch.Tensor, x: torch.Tensor, y: torch.Tensor) -> torch.Tensor:
        """Global flat index into ``_storage`` for points (n, ...) of envs ``env_ids`` (dummy if outside)."""
        j = torch.floor((x - C.GRID_ORIGIN_X) / C.GRID_RES).long()
        i = torch.floor((y - C.GRID_ORIGIN_Y) / C.GRID_RES).long()
        inside = (j >= 0) & (j < C.GRID_W) & (i >= 0) & (i < C.GRID_H)
        shape = [-1] + [1] * (x.dim() - 1)
        flat = env_ids.view(shape) * self.hw + i * C.GRID_W + j
        return torch.where(inside, flat, torch.full_like(flat, self.dummy))

    def integrate_scan(
        self,
        env_ids: torch.Tensor,
        true_pose: torch.Tensor,
        believed_pose: torch.Tensor,
        box_c: torch.Tensor,
        box_h: torch.Tensor,
        box_yaw: torch.Tensor,
        box_active: torch.Tensor,
        valid: torch.Tensor,
        range_noise: float = 0.01,
        p_miss: float = 0.02,
        p_spurious: float = 0.002,
        p_clear_occupied: float = 0.3,
    ) -> None:
        """Integrate one 360 deg scan per env in ``env_ids`` (rows of the other tensors), where ``valid``."""
        n = env_ids.numel()
        if n == 0:
            return
        dev = self.device
        rel = self.ray_offsets.unsqueeze(0) + torch.rand(n, 1, device=dev) * (2 * math.pi / self.num_rays)
        r = ray_box_distance(true_pose[:, :2], true_pose[:, 2:3] + rel, box_c, box_h, box_yaw, box_active,
                             self.max_range)  # (n, R)
        hit = r < self.max_range
        r_meas = (r + range_noise * torch.randn_like(r)).clamp(min=0.0)
        r_meas = torch.where(hit, r_meas, r)
        rec_hit = hit & (torch.rand_like(r) >= p_miss)  # missed returns: no occupied mark, no free marks behind
        # ray end points in the map, written with the believed pose
        ang_b = believed_pose[:, 2:3] + rel
        cb, sb = torch.cos(ang_b), torch.sin(ang_b)
        bx, by = believed_pose[:, 0:1], believed_pose[:, 1:2]

        # ---- free cells along the ray (up to half a cell before the measured hit)
        free_len = torch.where(hit, r_meas - 0.5 * C.GRID_RES, r_meas)  # (n, R)
        free_len = torch.where(hit & ~rec_hit, torch.zeros_like(free_len), free_len)
        # free-space samples with a random sub-step offset per ray (covers every cell over a few scans)
        s_k = self.s.view(1, 1, -1) + torch.rand(n, self.num_rays, 1, device=dev) * self.sample_step
        sx = bx.unsqueeze(-1) + s_k * cb.unsqueeze(-1)  # (n, R, S)
        sy = by.unsqueeze(-1) + s_k * sb.unsqueeze(-1)
        idx = self._cell_index(env_ids, sx, sy)
        use = (s_k < free_len.unsqueeze(-1)) & valid.view(-1, 1, 1)
        idx = torch.where(use, idx, torch.full_like(idx, self.dummy)).reshape(-1)
        cur = self._storage[idx]
        clear = (cur == C.CELL_UNKNOWN) | ((cur >= C.OCC_THRESHOLD) & (torch.rand(idx.shape, device=dev) < p_clear_occupied))
        new = torch.where(clear, torch.zeros_like(cur), cur)
        self._storage[idx] = new

        # ---- occupied end points (+ spurious returns at a random distance along the ray)
        hx = bx + r_meas * cb
        hy = by + r_meas * sb
        hidx = self._cell_index(env_ids, hx, hy)
        hidx = torch.where(rec_hit & valid.view(-1, 1), hidx, torch.full_like(hidx, self.dummy))
        spur = (torch.rand_like(r) < p_spurious) & valid.view(-1, 1)
        rs = 0.15 + torch.rand_like(r) * (r_meas - 0.15).clamp(min=0.0)
        sidx = self._cell_index(env_ids, bx + rs * cb, by + rs * sb)
        sidx = torch.where(spur & (r_meas > 0.2), sidx, torch.full_like(sidx, self.dummy))
        all_idx = torch.cat([hidx.reshape(-1), sidx.reshape(-1)])
        self._storage[all_idx] = C.CELL_OCCUPIED
        self._storage[self.dummy] = C.CELL_UNKNOWN
