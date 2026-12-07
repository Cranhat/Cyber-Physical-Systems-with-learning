# SPDX-License-Identifier: MIT
"""The training-side (torch, ``benny_nav/obs_torch.py``) and deployment-side (numpy, ``deploy/obs_numpy.py``)
observation builders must produce the same vector for the same grid / pose / goal / velocity / previous action.

Needs torch (run it with the Isaac Sim python, from the repo root)::

    ~/Omniverse/isaacsim-6.2/python.sh benny_nav/deploy/tests/test_obs_equivalence.py
    # or: python -m pytest benny_nav/deploy/tests  (skipped automatically when torch is missing)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

try:
    import torch
except ImportError:  # pragma: no cover
    torch = None

from benny_nav.deploy import contract as C  # noqa: E402
from benny_nav.deploy import obs_numpy  # noqa: E402


def _random_grids(rng: np.random.Generator, count: int) -> np.ndarray:
    """Canonical grids with unknown / free background, random boxes and a few speckles."""
    grids = np.full((count, C.GRID_H, C.GRID_W), C.CELL_UNKNOWN, dtype=np.int8)
    for g in grids:
        g[rng.random(g.shape) < rng.uniform(0.0, 1.0)] = C.CELL_FREE
        for _ in range(rng.integers(0, 6)):
            i0, j0 = rng.integers(0, C.GRID_H), rng.integers(0, C.GRID_W)
            g[i0 : i0 + rng.integers(1, 6), j0 : j0 + rng.integers(1, 6)] = C.CELL_OCCUPIED
        g[rng.random(g.shape) < 0.01] = C.CELL_OCCUPIED
        g[rng.random(g.shape) < 0.005] = 70  # intermediate probability (>= OCC_THRESHOLD -> occupied)
        g[rng.random(g.shape) < 0.005] = 30  # (< OCC_THRESHOLD -> free)
    return grids


def _hist_rows(rng: np.random.Generator, m: int) -> np.ndarray:
    """(m, 2) executed previous actions (rotation [deg], move [m]); some all-zero (first decision of a goal)."""
    h = np.stack([rng.uniform(-C.ROTATE_MAX_DEG, C.ROTATE_MAX_DEG, m), rng.uniform(0.0, C.MOVE_MAX_M, m)], -1)
    h[rng.random(m) < 0.2] = 0.0
    return h


def _compare(grids, poses, goals, vels, headings, hists, device="cpu"):
    from benny_nav.obs_torch import VirtualLidar, build_observation

    lidar = VirtualLidar(device)
    obs_t = build_observation(
        lidar,
        torch.as_tensor(grids, device=device),
        torch.as_tensor(poses, dtype=torch.float32, device=device),
        torch.as_tensor(goals, dtype=torch.float32, device=device),
        torch.as_tensor(vels, dtype=torch.float32, device=device),
        torch.as_tensor(headings, dtype=torch.float32, device=device),
        torch.as_tensor(hists, dtype=torch.float32, device=device),
    ).cpu().numpy()
    obs_n = np.stack(
        [
            obs_numpy.build_observation(
                grids[k], tuple(poses[k]), tuple(goals[k]), tuple(vels[k]), float(headings[k]),
                (float(hists[k][0]), float(hists[k][1])),
            )
            for k in range(len(grids))
        ]
    )
    return obs_t, obs_n


def _check(obs_t: np.ndarray, obs_n: np.ndarray, label: str) -> None:
    assert obs_t.shape == obs_n.shape == (len(obs_t), C.OBS_DIM)
    ray_diff = np.abs(obs_t[:, C.OBS_RAYS] - obs_n[:, C.OBS_RAYS])
    rest_diff = np.abs(obs_t[:, C.NUM_RAYS :] - obs_n[:, C.NUM_RAYS :])
    exact = float((ray_diff < 1e-6).mean())
    print(f"[{label}] rays identical: {100 * exact:.3f} %, max ray diff {ray_diff.max():.5f}, "
          f"max other diff {rest_diff.max():.2e}")
    # float32 cos/sin on different backends may differ by 1 ulp -> a sample exactly on a cell edge may flip by one
    # ray-marching step (0.02 m = 0.008 normalised). Anything beyond that is a real mismatch.
    assert ray_diff.max() <= C.RAY_STEP / C.RAY_D_MAX + 1e-6, "virtual LiDAR mismatch larger than one ray step"
    assert exact > 0.999, "too many virtual LiDAR rays differ"
    assert rest_diff.max() < 1e-4, "goal / heading / velocity / previous-action features differ"


def test_random_grids_cpu():
    if torch is None:
        import pytest

        pytest.skip("torch not installed")
    rng = np.random.default_rng(0)
    m = 400
    grids = _random_grids(rng, m)
    hx, hy = C.ARENA_SIZE_X / 2, C.ARENA_SIZE_Y / 2
    poses = np.stack([rng.uniform(-hx - 0.05, hx + 0.05, m), rng.uniform(-hy - 0.05, hy + 0.05, m),
                      rng.uniform(-math.pi, math.pi, m)], -1)
    goals = np.stack([rng.uniform(-hx, hx, m), rng.uniform(-hy, hy, m)], -1)
    vels = rng.normal(0.0, 0.1, (m, 2))
    headings = poses[:, 2] + rng.normal(0.0, 0.02, m)
    hists = _hist_rows(rng, m)
    _check(*_compare(grids, poses, goals, vels, headings, hists, "cpu"), "random/cpu")
    if torch.cuda.is_available():
        _check(*_compare(grids, poses, goals, vels, headings, hists, "cuda"), "random/cuda")


def test_slam_grids():
    """Grids produced by the simulated SLAM of the training env (realistic maps)."""
    if torch is None:
        import pytest

        pytest.skip("torch not installed")
    from benny_nav.sim_slam import Obstacles, SlamGridSim

    torch.manual_seed(0)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    m = 64
    slam = SlamGridSim(m, dev)

    def rand_xy(k):
        return torch.stack([torch.rand(m, k, device=dev) * 1.6 - 0.8, torch.rand(m, k, device=dev) * 1.6 - 0.8], -1)

    # boxes incl. a thin "book" (0.03 m) and a wall, plus cylinders
    box_h = torch.tensor([[0.07, 0.07], [0.015, 0.125], [0.02, 0.30]], device=dev).expand(m, 3, 2)
    obs = Obstacles(rand_xy(3), box_h, torch.rand(m, 3, device=dev) * 3.0, torch.rand(m, 3, device=dev) < 0.7,
                    rand_xy(2), torch.tensor([0.05, 0.08], device=dev).expand(m, 2),
                    torch.rand(m, 2, device=dev) < 0.7)
    ids = torch.arange(m, device=dev)
    for _ in range(3):
        pose = torch.stack([torch.rand(m, device=dev) * 1.6 - 0.8, torch.rand(m, device=dev) * 1.6 - 0.8,
                            torch.rand(m, device=dev) * 6.0 - 3.0], -1)
        slam.integrate_scan(ids, pose, pose + 0.01 * torch.randn_like(pose), obs,
                            torch.ones(m, dtype=torch.bool, device=dev))
    grids = slam.grid.cpu().numpy()
    rng = np.random.default_rng(1)
    poses = np.stack([rng.uniform(-0.9, 0.9, m), rng.uniform(-0.9, 0.9, m), rng.uniform(-math.pi, math.pi, m)], -1)
    goals = np.stack([rng.uniform(-1.0, 1.0, m), rng.uniform(-1.0, 1.0, m)], -1)
    _check(*_compare(grids, poses, goals, np.zeros((m, 2)), poses[:, 2], _hist_rows(rng, m), dev), "slam")


def test_inflation_closes_diagonal_gaps():
    """A 1-cell diagonal line (a thin book at 45 deg) lets rays slip between its corner-touching cells; after the
    inflation no ray crosses it; obstacles outside the arena are not inflated into it; torch == numpy."""
    g = np.zeros((C.GRID_H, C.GRID_W), dtype=np.int8)
    i0, j0 = C.GRID_H // 2 - 4, C.GRID_W // 2 - 4
    for k in range(9):
        g[i0 + k, j0 + k] = C.CELL_OCCUPIED  # diagonal line through the arena centre, 45 deg
    g[0, 10] = C.CELL_OCCUPIED  # outside the arena (margin row)
    spec = obs_numpy.DEFAULT_SPEC
    raw = obs_numpy.apply_arena_mask(g, spec)
    infl = obs_numpy.policy_grid(g, spec)
    assert not spec.outside[2, 10] and infl[2, 10] < C.OCC_THRESHOLD, "obstacle outside the arena inflated inward"
    assert infl[i0 + 1, j0] >= C.OCC_THRESHOLD and infl[i0, j0 + 1] >= C.OCC_THRESHOLD, "line not inflated"
    # from the upper-left side, rays crossing the line at ~45 deg (bearing -45 deg): raw grid leaks, inflated does not
    cx = C.GRID_ORIGIN_X + (j0 + 4.5) * C.GRID_RES
    cy = C.GRID_ORIGIN_Y + (i0 + 4.5) * C.GRID_RES
    hits_raw, hits_inf = [], []
    for off in np.linspace(-0.12, 0.12, 25):
        x, y = cx - 0.15 + off, cy + 0.15 + off  # 0.21 m from the line, shifted along it
        yaw = -math.pi / 4  # facing the line perpendicularly
        hits_raw.append(obs_numpy.virtual_lidar(raw, x, y, yaw, spec)[0] * C.RAY_D_MAX)
        hits_inf.append(obs_numpy.virtual_lidar(infl, x, y, yaw, spec)[0] * C.RAY_D_MAX)
    assert max(hits_inf) < 0.25, f"inflated line leaks (max range {max(hits_inf):.2f} m)"
    assert np.mean(hits_inf) < np.mean(hits_raw), "inflation should bring the line closer"
    if torch is not None:
        from benny_nav.obs_torch import VirtualLidar

        t = VirtualLidar("cpu").policy_grid(torch.as_tensor(g).unsqueeze(0))[0].numpy()
        assert np.array_equal(t, infl), "torch / numpy inflation differ"


def test_resample_identity():
    """A SLAM grid that is exactly the canonical grid (same origin / resolution) is resampled without change, and
    an arena placed off the map origin gives the same observation as the canonical frame."""
    rng = np.random.default_rng(2)
    canon = _random_grids(rng, 1)[0]
    same = obs_numpy.resample_to_arena_grid(canon, C.GRID_RES, C.GRID_ORIGIN_X, C.GRID_ORIGIN_Y)
    assert np.array_equal(same, canon)
    # embed the canonical grid in a bigger SLAM map with the arena centre at (1.3, -0.45) [whole cells]
    big = np.full((80, 120), C.CELL_UNKNOWN, dtype=np.int8)
    off_i, off_j = 17, 33
    big[off_i : off_i + C.GRID_H, off_j : off_j + C.GRID_W] = canon
    ox, oy = -3.0, -2.0
    acx = ox + off_j * C.GRID_RES - C.GRID_ORIGIN_X
    acy = oy + off_i * C.GRID_RES - C.GRID_ORIGIN_Y
    res = obs_numpy.resample_to_arena_grid(big, C.GRID_RES, ox, oy, 0.0, acx, acy, 0.0)
    assert np.array_equal(res, canon)
    # 90 deg rotated arena: rotate the canonical content into the map and back
    big_r = np.full((140, 140), C.CELL_UNKNOWN, dtype=np.int8)
    # arena x axis = map +y: canonical (i, j) -> map cell (row = 50 + j, col = 90 - i - 1)
    for i in range(C.GRID_H):
        for j in range(C.GRID_W):
            big_r[50 + j, 90 - 1 - i] = canon[i, j]
    ox, oy = -3.5, -3.5
    # canonical cell centre (j+0.5, i+0.5)*res + origin_c -> map: centre + R90 * p
    acx = ox + (90 * C.GRID_RES) + C.GRID_ORIGIN_Y  # x of the arena centre
    acy = oy + 50 * C.GRID_RES - C.GRID_ORIGIN_X
    res_r = obs_numpy.resample_to_arena_grid(big_r, C.GRID_RES, ox, oy, 0.0, acx, acy, math.pi / 2)
    assert np.array_equal(res_r, canon), "rotated arena resampling mismatch"
    print("[resample] identity / offset / rotated arena: OK")


if __name__ == "__main__":
    test_resample_identity()
    test_random_grids_cpu()
    test_slam_grids()
    test_inflation_closes_diagonal_gaps()
    print("ALL OK")
