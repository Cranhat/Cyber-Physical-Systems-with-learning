# SPDX-License-Identifier: MIT
"""Batched obstacle geometry and a simulated SLAM occupancy grid (pure torch).

Scans are ray-cast from the true pose but written into the grid with the believed (SLAM) pose, so localisation error
distorts the map the way it does on the real robot.
"""

from __future__ import annotations

import math
from typing import NamedTuple

import torch

from .deploy import contract as C


def ray_box_distance(
    origin: torch.Tensor,
    angles: torch.Tensor,
    box_c: torch.Tensor,
    box_h: torch.Tensor,
    box_yaw: torch.Tensor,
    box_active: torch.Tensor,
    max_range: float,
) -> torch.Tensor:
    """(N, R) distance along each ray to the first active box (slab method); 0 inside a box, ``max_range`` on a miss.

    Shapes: origin (N, 2), angles (N, R), box_c / box_h (N, B, 2), box_yaw / box_active (N, B).
    """
    cy, sy = torch.cos(box_yaw), torch.sin(box_yaw)  # (N, B)
    rel = origin.unsqueeze(1) - box_c  # (N, B, 2)
    ox = (cy * rel[..., 0] + sy * rel[..., 1]).unsqueeze(1)  # (N, 1, B)
    oy = (-sy * rel[..., 0] + cy * rel[..., 1]).unsqueeze(1)
    ca, sa = torch.cos(angles).unsqueeze(-1), torch.sin(angles).unsqueeze(-1)  # (N, R, 1)
    cyb, syb = cy.unsqueeze(1), sy.unsqueeze(1)
    dx = cyb * ca + syb * sa  # (N, R, B), box frame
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


def ray_circle_distance(
    origin: torch.Tensor,
    angles: torch.Tensor,
    cyl_c: torch.Tensor,
    cyl_r: torch.Tensor,
    cyl_active: torch.Tensor,
    max_range: float,
) -> torch.Tensor:
    """Like ``ray_box_distance`` for cylinders: cyl_c (N, K, 2), cyl_r / cyl_active (N, K)."""
    if cyl_c.shape[1] == 0:
        return torch.full(angles.shape, max_range, device=angles.device, dtype=angles.dtype)
    rel = (origin.unsqueeze(1) - cyl_c).unsqueeze(1)  # (N, 1, K, 2)
    dx, dy = torch.cos(angles).unsqueeze(-1), torch.sin(angles).unsqueeze(-1)  # (N, R, 1)
    b = rel[..., 0] * dx + rel[..., 1] * dy  # (N, R, K)
    c = (rel ** 2).sum(-1) - cyl_r.unsqueeze(1) ** 2  # (N, 1, K)
    disc = b * b - c
    t = -b - torch.sqrt(disc.clamp(min=0.0))
    inside = c <= 0.0
    hit = ((disc >= 0.0) & (t >= 0.0)) | inside
    t = torch.where(inside, torch.zeros_like(t), t)
    hit = hit & cyl_active.unsqueeze(1)
    t = torch.where(hit, t, torch.full_like(t, max_range))
    return t.min(dim=-1).values.clamp(max=max_range)


def point_circle_distance(p: torch.Tensor, cyl_c: torch.Tensor, cyl_r: torch.Tensor, cyl_active: torch.Tensor,
                          far: float = 10.0) -> torch.Tensor:
    """Distance from points (N, 2) or (N, P, 2) to the nearest active cylinder surface (0 inside)."""
    squeeze = p.dim() == 2
    if squeeze:
        p = p.unsqueeze(1)
    if cyl_c.shape[1] == 0:
        d = torch.full(p.shape[:2], far, device=p.device, dtype=p.dtype)
    else:
        d = (torch.linalg.norm(p.unsqueeze(2) - cyl_c.unsqueeze(1), dim=-1) - cyl_r.unsqueeze(1)).clamp(min=0.0)
        d = torch.where(cyl_active.unsqueeze(1), d, torch.full_like(d, far)).min(dim=-1).values
    return d.squeeze(1) if squeeze else d


class Obstacles(NamedTuple):
    box_c: torch.Tensor  # (N, B, 2)
    box_h: torch.Tensor  # (N, B, 2) half extents
    box_yaw: torch.Tensor  # (N, B)
    box_active: torch.Tensor  # (N, B) bool
    cyl_c: torch.Tensor  # (N, K, 2)
    cyl_r: torch.Tensor  # (N, K)
    cyl_active: torch.Tensor  # (N, K) bool

    def select(self, ids: torch.Tensor) -> "Obstacles":
        return Obstacles(*(t[ids] for t in self))


def ray_obstacle_distance(origin: torch.Tensor, angles: torch.Tensor, obs: Obstacles, max_range: float) -> torch.Tensor:
    d_box = ray_box_distance(origin, angles, obs.box_c, obs.box_h, obs.box_yaw, obs.box_active, max_range)
    d_cyl = ray_circle_distance(origin, angles, obs.cyl_c, obs.cyl_r, obs.cyl_active, max_range)
    return torch.minimum(d_box, d_cyl)


def point_obstacle_distance(p: torch.Tensor, obs: Obstacles) -> torch.Tensor:
    d_box = point_box_distance(p, obs.box_c, obs.box_h, obs.box_yaw, obs.box_active)
    d_cyl = point_circle_distance(p, obs.cyl_c, obs.cyl_r, obs.cyl_active)
    return torch.minimum(d_box, d_cyl)


def boundary_distance(xy: torch.Tensor) -> torch.Tensor:
    """Distance from points (..., 2) to the arena boundary (negative outside)."""
    return torch.minimum(C.ARENA_SIZE_X / 2 - xy[..., 0].abs(), C.ARENA_SIZE_Y / 2 - xy[..., 1].abs())


def wrap_to_pi(a: torch.Tensor) -> torch.Tensor:
    return torch.atan2(torch.sin(a), torch.cos(a))


class SlamGridSim:
    """One canonical occupancy grid per env (int8, ROS values -1 / 0 / 100) built from simulated scans."""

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
        # masked writes go to an extra dummy cell at the end (avoids boolean indexing and a host sync)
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
        """Flat index into ``_storage`` (``dummy`` outside the grid)."""
        j = torch.floor((x - C.GRID_ORIGIN_X) / C.GRID_RES).long()
        i = torch.floor((y - C.GRID_ORIGIN_Y) / C.GRID_RES).long()
        inside = (j >= 0) & (j < C.GRID_W) & (i >= 0) & (i < C.GRID_H)
        shape = [-1] + [1] * (x.dim() - 1)
        flat = env_ids.view(shape) * self.hw + i * C.GRID_W + j
        return torch.where(inside, flat, torch.full_like(flat, self.dummy))

    def scan_hits(
        self,
        env_ids: torch.Tensor,
        true_pose: torch.Tensor,
        write_pose: torch.Tensor,
        obstacles: Obstacles,
        num_rays: int = 360,
        max_range: float = C.RAY_D_MAX,
        min_range: float = C.SCAN_MIN_RANGE,
        range_noise: float = 0.01,
        p_miss: float = 0.03,
    ) -> torch.Tensor:
        """(n, num_rays) storage indices of one scan's returns placed with ``write_pose`` (``dummy`` = no return)."""
        n = env_ids.numel()
        dev = self.device
        rel = torch.arange(num_rays, dtype=torch.float32, device=dev).unsqueeze(0) * (2 * math.pi / num_rays) + \
            torch.rand(n, 1, device=dev) * (2 * math.pi / num_rays)
        r = ray_obstacle_distance(true_pose[:, :2], true_pose[:, 2:3] + rel, obstacles, max_range)
        ok = (r < max_range) & (torch.rand_like(r) >= p_miss)
        r = (r + range_noise * torch.randn_like(r)).clamp(min=0.0)
        ok &= r >= min_range
        ang = write_pose[:, 2:3] + rel
        idx = self._cell_index(env_ids, write_pose[:, 0:1] + r * torch.cos(ang), write_pose[:, 1:2] + r * torch.sin(ang))
        return torch.where(ok, idx, torch.full_like(idx, self.dummy))

    def integrate_scan(
        self,
        env_ids: torch.Tensor,
        true_pose: torch.Tensor,
        believed_pose: torch.Tensor,
        obstacles: Obstacles,
        valid: torch.Tensor,
        range_noise: float = 0.01,
        p_miss: float = 0.02,
        p_spurious: float = 0.002,
        p_clear_occupied: float = 0.3,
    ) -> None:
        """Integrate one scan per row where ``valid``. Occupied cells seen free are cleared only with
        ``p_clear_occupied`` (mimics log-odds inertia)."""
        n = env_ids.numel()
        if n == 0:
            return
        chunk = 4096  # bounds the (n, rays, samples) temporaries
        if n > chunk:
            for i in range(0, n, chunk):
                sl = slice(i, i + chunk)
                self.integrate_scan(env_ids[sl], true_pose[sl], believed_pose[sl],
                                    Obstacles(*(t[sl] for t in obstacles)), valid[sl], range_noise=range_noise,
                                    p_miss=p_miss, p_spurious=p_spurious, p_clear_occupied=p_clear_occupied)
            return
        dev = self.device
        rel = self.ray_offsets.unsqueeze(0) + torch.rand(n, 1, device=dev) * (2 * math.pi / self.num_rays)
        r = ray_obstacle_distance(true_pose[:, :2], true_pose[:, 2:3] + rel, obstacles, self.max_range)  # (n, R)
        hit = r < self.max_range
        r_meas = (r + range_noise * torch.randn_like(r)).clamp(min=0.0)
        r_meas = torch.where(hit, r_meas, r)
        rec_hit = hit & (torch.rand_like(r) >= p_miss)  # a missed return marks nothing along its ray
        ang_b = believed_pose[:, 2:3] + rel
        cb, sb = torch.cos(ang_b), torch.sin(ang_b)
        bx, by = believed_pose[:, 0:1], believed_pose[:, 1:2]

        # free cells up to half a cell before the hit
        free_len = torch.where(hit, r_meas - 0.5 * C.GRID_RES, r_meas)  # (n, R)
        free_len = torch.where(hit & ~rec_hit, torch.zeros_like(free_len), free_len)
        # random sub-step offset per ray so every cell gets sampled over a few scans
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

        # occupied end points + spurious returns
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
