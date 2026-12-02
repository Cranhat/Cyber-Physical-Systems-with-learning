# SPDX-License-Identifier: MIT
"""Offline tests of the deployment module (numpy + onnxruntime only; needs models/policy.onnx).

    python -m pytest benny_nav/deploy/tests/test_decider_offline.py     # from the repo root
    python benny_nav/deploy/tests/test_decider_offline.py               # without pytest
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from benny_nav.deploy import BennyDecider, MapInfo, contract as C  # noqa: E402
from benny_nav.deploy.example_offline import run_episode, synthetic_map  # noqa: E402
from benny_nav.deploy.obs_numpy import build_observation, resample_to_arena_grid  # noqa: E402


def test_done_inside_success_radius():
    d = BennyDecider()
    grid, info, _ = synthetic_map()
    assert d.decide(grid, info, (0.5, 0.2, 1.0), (0, 0), None, (0.5 + 0.1, 0.2 + 0.05)) == ("done", None)
    kind, _ = d.decide(grid, info, (0.5, 0.2, 1.0), (0, 0), None, (0.5 + 0.3, 0.2))
    assert kind in ("move", "rotate")


def test_command_values_and_units():
    grid, info, _ = synthetic_map(boxes=())
    pose, goal = (-0.5, 0.0, 0.0), (-0.5, 0.35)  # goal on the left -> the policy must rotate left first
    d = BennyDecider()
    assert d.decide(grid, info, pose, (0, 0), None, goal, None) == ("rotate", 20.0)
    d_rad = BennyDecider(ROTATE_UNIT="rad", ROTATE_STEP=math.radians(20.0))
    kind, val = d_rad.decide(grid, info, pose, (0, 0), None, goal, None)
    assert kind == "rotate" and abs(val - math.radians(20.0)) < 1e-6
    d_neg = BennyDecider(ROTATE_SIGN=-1)
    assert d_neg.decide(grid, info, pose, (0, 0), None, goal, None) == ("rotate", -20.0)
    kind, val = d.decide(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.0), None)  # straight ahead
    assert (kind, val) == ("move", 0.15)


def test_arena_placement_is_a_pure_frame_change():
    """Arena placed at (0.7, -0.3) rotated 30 deg in the map == canonical case, if everything is moved along."""
    grid, info, _ = synthetic_map()
    canon = resample_to_arena_grid(grid, info.resolution, info.origin_x, info.origin_y)
    ref = build_observation(canon, (-0.3, 0.1, 0.4), (0.6, -0.2), (0.0, 0.0), None, 1)
    cx, cy, yaw = 0.7, -0.3, math.radians(30.0)
    c, s = math.cos(yaw), math.sin(yaw)

    def to_map(px, py):
        return cx + c * px - s * py, cy + s * px + c * py

    # build a rotated SLAM map by sampling the canonical one (fine grid to avoid aliasing at 0.05 m)
    res = 0.01
    h, w = 400, 500
    ox, oy = cx - 2.5, cy - 2.0
    jj, ii = np.meshgrid(np.arange(w), np.arange(h))
    mx = ox + (jj + 0.5) * res
    my = oy + (ii + 0.5) * res
    ax = c * (mx - cx) + s * (my - cy)
    ay = -s * (mx - cx) + c * (my - cy)
    j = np.floor((ax - C.GRID_ORIGIN_X) / C.GRID_RES).astype(int)
    i = np.floor((ay - C.GRID_ORIGIN_Y) / C.GRID_RES).astype(int)
    inside = (j >= 0) & (j < C.GRID_W) & (i >= 0) & (i < C.GRID_H)
    big = np.full((h, w), -1, dtype=np.int8)
    big[inside] = canon[i[inside], j[inside]]
    d = BennyDecider(ARENA_CENTER_X=cx, ARENA_CENTER_Y=cy, ARENA_YAW_DEG=30.0)
    px, py = to_map(-0.3, 0.1)
    gx, gy = to_map(0.6, -0.2)
    obs = d.observation(big, MapInfo(res, ox, oy, 0.0), (px, py, 0.4 + yaw), (0.0, 0.0), None, (gx, gy), 1)
    diff = np.abs(obs - ref)
    # nearest-neighbour resampling of a rotated map may move a few boundary cells by one cell
    assert np.median(diff[C.OBS_RAYS]) < 1e-6 and diff[C.OBS_RAYS].max() <= 0.05
    assert diff[C.NUM_RAYS:].max() < 1e-5


def test_closed_loop_reaches_goal():
    d = BennyDecider()
    successes = 0
    cases = [((-0.7, 0.1, 0.0), (0.75, 0.15)), ((-0.7, -0.2, 1.5), (0.7, 0.2)), ((0.7, 0.2, 3.0), (-0.7, -0.2)),
             ((0.0, -0.3, 0.0), (0.0, 0.3)), ((-0.8, 0.3, -1.0), (0.2, -0.35))]
    for start, goal in cases:
        ok, path = run_episode(d, start, goal, verbose=False)
        successes += int(ok)
    assert successes >= 4, f"only {successes}/{len(cases)} synthetic episodes reached the goal"


if __name__ == "__main__":
    test_done_inside_success_radius()
    test_command_values_and_units()
    test_arena_placement_is_a_pure_frame_change()
    test_closed_loop_reaches_goal()
    print("ALL OK")
