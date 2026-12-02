# SPDX-License-Identifier: MIT
"""Batched torch implementation of the policy observation (training side).

Twin of ``benny_nav/deploy/obs_numpy.py`` (deployment side); ``benny_nav/deploy/tests/test_obs_equivalence.py``
checks that both give the same observation. Keep them in sync: same operations, same order, float32 arithmetic.
"""

from __future__ import annotations

import torch

from .deploy import contract as C


def arena_outside_mask(device: torch.device | str) -> torch.Tensor:
    """(H, W) bool: canonical cells whose centre lies outside the arena rectangle (the virtual wall)."""
    jj = torch.arange(C.GRID_W, dtype=torch.float64, device=device)
    ii = torch.arange(C.GRID_H, dtype=torch.float64, device=device)
    cx = C.GRID_ORIGIN_X + (jj + 0.5) * C.GRID_RES
    cy = C.GRID_ORIGIN_Y + (ii + 0.5) * C.GRID_RES
    out_x = cx.abs() > C.ARENA_SIZE_X / 2
    out_y = cy.abs() > C.ARENA_SIZE_Y / 2
    return out_y[:, None] | out_x[None, :]


class VirtualLidar:
    """Ray marching of NUM_RAYS CCW rays on a batch of arena-masked canonical grids."""

    def __init__(self, device: torch.device | str):
        self.device = device
        self.outside = arena_outside_mask(device)
        self.offsets = torch.arange(C.NUM_RAYS, dtype=torch.float32, device=device) * torch.tensor(
            C.RAY_SPACING_RAD, dtype=torch.float32
        ).to(device)
        self.s = torch.arange(1, C.RAY_NUM_SAMPLES + 1, dtype=torch.float32, device=device) * torch.tensor(
            C.RAY_STEP, dtype=torch.float32
        ).to(device)

    def mask(self, grid: torch.Tensor) -> torch.Tensor:
        """(N, H, W) int8 -> copy with the outside of the arena set to 100."""
        return torch.where(self.outside.unsqueeze(0), torch.full_like(grid, C.CELL_OCCUPIED), grid)

    def ranges(self, masked_grid: torch.Tensor, pose: torch.Tensor) -> torch.Tensor:
        """Normalised ranges (N, NUM_RAYS) from poses (N, 3) = (x, y, yaw) in the arena frame."""
        n = pose.shape[0]
        ang = pose[:, 2:3].float() + self.offsets.unsqueeze(0)  # (N, R)
        c = torch.cos(ang)
        s = torch.sin(ang)
        px = pose[:, 0:1, None].float() + self.s.view(1, 1, -1) * c.unsqueeze(-1)  # (N, R, S)
        py = pose[:, 1:2, None].float() + self.s.view(1, 1, -1) * s.unsqueeze(-1)
        j = torch.floor((px - C.GRID_ORIGIN_X) / C.GRID_RES).long()
        i = torch.floor((py - C.GRID_ORIGIN_Y) / C.GRID_RES).long()
        inside = (j >= 0) & (j < C.GRID_W) & (i >= 0) & (i < C.GRID_H)
        flat = torch.where(inside, i * C.GRID_W + j, torch.zeros_like(i)).view(n, -1)
        vals = torch.gather(masked_grid.reshape(n, -1), 1, flat).view(n, C.NUM_RAYS, C.RAY_NUM_SAMPLES)
        occ = (~inside) | (vals >= C.OCC_THRESHOLD)
        first = torch.argmax(occ.to(torch.uint8), dim=-1)
        any_hit = occ.any(dim=-1)
        rng = torch.where(any_hit, self.s[first], torch.full_like(self.s[first], C.RAY_D_MAX))
        return rng / C.RAY_D_MAX


def build_observation(
    lidar: VirtualLidar,
    grid: torch.Tensor,
    pose: torch.Tensor,
    goal_xy: torch.Tensor,
    velocity: torch.Tensor,
    heading_yaw: torch.Tensor,
    prev_action: torch.Tensor,
) -> torch.Tensor:
    """Batched observation (N, OBS_DIM). All in the arena frame.

    Args:
        grid: (N, H, W) int8 canonical grids, NOT masked.
        pose: (N, 3) robot (x, y, yaw) as seen by the policy.
        goal_xy: (N, 2).
        velocity: (N, 2) = (v, w).
        heading_yaw: (N,) yaw for the heading feature.
        prev_action: (N,) long, -1 = none (all-zeros one-hot).
    """
    rays = lidar.ranges(lidar.mask(grid), pose)
    pose = pose.float()
    rel = goal_xy.float() - pose[:, :2]
    dist = torch.linalg.norm(rel, dim=-1)
    psi = torch.atan2(rel[:, 1], rel[:, 0]) - pose[:, 2]
    psi = torch.atan2(torch.sin(psi), torch.cos(psi))
    goal = torch.stack(
        [(dist / C.GOAL_DIST_SCALE).clamp(max=C.GOAL_DIST_CLIP), torch.sin(psi), torch.cos(psi)], dim=-1
    )
    heading = torch.stack([torch.sin(heading_yaw.float()), torch.cos(heading_yaw.float())], dim=-1)
    vel = torch.stack([velocity[:, 0] / C.V_NORM, velocity[:, 1] / C.W_NORM], dim=-1).clamp(-C.VEL_CLIP, C.VEL_CLIP)
    valid = (prev_action >= 0) & (prev_action < C.NUM_ACTIONS)
    prev = torch.nn.functional.one_hot(prev_action.clamp(0, C.NUM_ACTIONS - 1), C.NUM_ACTIONS).float()
    prev = prev * valid.unsqueeze(-1).float()
    return torch.cat([rays, goal, heading, vel, prev], dim=-1)
