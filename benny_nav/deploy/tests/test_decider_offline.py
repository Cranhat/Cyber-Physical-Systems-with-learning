# SPDX-License-Identifier: MIT
"""Offline tests of the deployment module (numpy + onnxruntime only; needs models/policy.onnx).

    python -m pytest benny_nav/deploy/tests/test_decider_offline.py     # from the repo root
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from benny_nav.deploy import BennyDecider, MapInfo, contract as C, scan_to_points  # noqa: E402
from benny_nav.deploy.example_offline import run_episode, synthetic_map  # noqa: E402
from benny_nav.deploy.obs_numpy import build_observation, resample_to_arena_grid  # noqa: E402


def forced(d: BennyDecider, a_rot: float, a_move: float) -> BennyDecider:
    """Make the "policy" always output (a_rot, a_move)."""
    d.policy_output = lambda obs, advance=True: np.array([a_rot, a_move], dtype=np.float32)
    return d


def test_action_mapping():
    assert C.action_to_command(0.0, -1.0) == (0.0, 0.0)
    assert C.action_to_command(1.0, 1.0) == (180.0, 0.5)
    assert C.action_to_command(-0.5, 0.0) == (-90.0, 0.25)
    assert C.action_to_command(0.005, -0.9)[0] == 0.0  # 0.9 deg < ROTATE_MIN_DEG
    assert C.action_to_command(0.0, -0.9)[1] == 0.0  # 0.025 m < MOVE_MIN_M
    assert C.action_to_command(3.0, 7.0) == (180.0, 0.5)  # clipped


def test_done_inside_success_radius():
    d = BennyDecider()
    grid, info, _ = synthetic_map()
    assert d.decide(grid, info, (0.5, 0.2, 1.0), (0, 0), None, (0.5 + 0.1, 0.2 + 0.05)).kind == "done"
    assert d.decide(grid, info, (0.5, 0.2, 1.0), (0, 0), None, (0.5 + 0.6, 0.2)).kind in ("go", "wait")


def test_commands_units_and_order():
    grid, info, _ = synthetic_map(boxes=())
    d = forced(BennyDecider(SAFETY_FILTER=False), 0.25, 0.2)  # +45 deg, then 0.30 m
    dec = d.decide(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.5))
    assert [k for k, _ in dec.commands] == ["rotate", "move"]
    assert np.allclose([v for _, v in dec.commands], [45.0, 0.30], atol=1e-6)
    assert np.allclose(d.prev_action, (45.0, 0.30), atol=1e-6)
    dec = forced(BennyDecider(ROTATE_UNIT="rad", ROTATE_SIGN=-1), 0.25, -1.0).decide(
        grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.5))
    assert dec.kind == "go" and len(dec.commands) == 1 and abs(dec.commands[0][1] + math.radians(45.0)) < 1e-9
    dec = forced(BennyDecider(), 0.0, -1.0).decide(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.5))
    assert dec.kind == "wait" and dec.commands == []


def test_scan_to_points():
    pts = scan_to_points([1.0, np.inf, 0.05, 2.0], -math.pi / 2, math.pi / 2, 0.5, 0.0, math.pi / 2)
    # laser at (0.5, 0) facing +y: beam k at -90 + 90 k deg in the laser frame -> beam 0 along map +x, beam 3 along
    # map -y; the inf and the 0.05 m returns are dropped
    assert pts.shape == (2, 2)
    assert np.allclose(pts[0], (1.5, 0.0), atol=1e-9) and np.allclose(pts[1], (0.5, -2.0), atol=1e-9)


def test_scan_overlay_shows_unmapped_obstacle():
    grid, info, _ = synthetic_map(boxes=())
    d = BennyDecider()
    pts = np.array([[0.0 + 0.01 * k, -0.2 + 0.02 * k] for k in range(1)] + [[0.0, y] for y in np.linspace(-0.2, 0.2, 21)])
    o_map = d.observation(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.0), None)
    o_scan = d.observation(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.0), pts)
    assert o_map[0] * C.RAY_D_MAX > 1.4 and o_scan[0] * C.RAY_D_MAX < 0.5  # ray 0 (forward) now hits the scan wall
    assert not BennyDecider(SCAN_OVERLAY=False).observation(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.0),
                                                            pts)[0] * C.RAY_D_MAX < 0.5


def test_safety_filter_shortens_the_move():
    d = BennyDecider()
    grid, info, _ = synthetic_map(boxes=())
    canon = d.canonical(grid, info)
    # open arena: limited only by the border (robot at x = -0.5 facing +x: 0.5 m max anyway)
    assert abs(d.safe_distance(canon, (-0.5, 0.0, 0.0)) - 0.5) < 1e-6
    # border: robot 0.30 m from the edge facing it -> at most 0.30 - ROBOT_RADIUS - 1.5 cm margin
    assert abs(d.safe_distance(canon, (0.70, 0.0, 0.0)) - (0.30 - C.ROBOT_RADIUS - 0.015)) < 1e-6
    # a robot that overshot the line can always drive back inwards, never further out
    assert d.safe_distance(canon, (0.905, 0.0, math.pi)) > 0.4 and d.safe_distance(canon, (0.905, 0.0, 0.0)) == 0.0
    assert d.safe_distance(canon, (0.905, 0.0, math.pi / 2)) > 0.4  # along the edge: not limited by that edge
    # a standing book 0.35 m ahead: the robot stops ~SAFETY_RADIUS before the cells
    grid, info, _ = synthetic_map(boxes=((-0.15, 0.0, 0.015, 0.125),))
    sd = d.safe_distance(d.canonical(grid, info), (-0.5, 0.0, 0.0))
    assert 0.15 < sd < 0.25, sd
    # an obstacle 0.20 m beside the path does not limit it
    grid, info, _ = synthetic_map(boxes=((-0.2, 0.25, 0.05, 0.05),))
    assert abs(d.safe_distance(d.canonical(grid, info), (-0.5, 0.0, 0.0)) - 0.5) < 1e-6
    # an obstacle seen only in the scan also limits it
    grid, info, _ = synthetic_map(boxes=())
    pts = np.array([[-0.2, y] for y in np.linspace(-0.15, 0.15, 13)])
    assert d.safe_distance(d.canonical(grid, info, pts), (-0.5, 0.0, 0.0)) < 0.25
    # decide(): the policy wants 0.5 m straight into the book -> shortened, reported, prev_action = executed move
    grid, info, _ = synthetic_map(boxes=((-0.15, 0.0, 0.015, 0.125),))
    dd = forced(BennyDecider(), 0.0, 1.0)
    dec = dd.decide(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.0))
    assert dec.shortened and dec.commands == [("move", dec.move_m)] and dec.move_m < 0.25
    assert dd.prev_action == (0.0, dec.move_m) and dd.blocked_streak == 0
    # re-check after the rotation: the robot turned 20 deg more (right) than planned -> the move is shortened
    grid, info, _ = synthetic_map(boxes=((0.0, -0.10, 0.10, 0.04),))
    dd2 = forced(BennyDecider(), 0.0, 1.0)
    dec = dd2.decide(grid, info, (-0.5, 0.15, 0.0), (0, 0), None, (0.5, 0.15))
    assert dec.move_m > 0.4
    m2 = dd2.confirm_move(grid, info, (-0.5, 0.15, math.radians(-20.0)), dec.move_m)
    assert m2 < dec.move_m and dd2.prev_action == (0.0, m2)
    # nothing possible -> no move, blocked streak grows
    grid, info, _ = synthetic_map(boxes=((-0.38, 0.0, 0.015, 0.125),))
    dec = dd.decide(grid, info, (-0.5, 0.0, 0.0), (0, 0), None, (0.5, 0.0))
    assert dec.kind == "wait" and dd.blocked_streak == 1


def test_policy_memory():
    d = BennyDecider()
    grid, info, _ = synthetic_map()
    if not d.recurrent:
        return
    assert not d.hidden.any()
    a1 = d.decide(grid, info, (-0.5, 0.3, 0.0), (0, 0), None, (0.5, 0.3)).action
    assert d.hidden.any()
    a2 = d.decide(grid, info, (-0.5, 0.3, 0.0), (0, 0), None, (0.5, 0.3), prev_action=None).action
    d.reset()
    assert not d.hidden.any() and d.prev_action is None
    a3 = d.decide(grid, info, (-0.5, 0.3, 0.0), (0, 0), None, (0.5, 0.3)).action
    assert np.allclose(a1, a3, atol=1e-6) and not np.allclose(a1, a2, atol=1e-6)  # memory changes the output


def test_arena_placement_is_a_pure_frame_change():
    """Arena placed at (0.7, -0.3) rotated 30 deg in the map == canonical case, if everything is moved along."""
    grid, info, _ = synthetic_map()
    canon = resample_to_arena_grid(grid, info.resolution, info.origin_x, info.origin_y)
    ref = build_observation(canon, (-0.3, 0.1, 0.4), (0.6, -0.2), (0.0, 0.0), None, (20.0, 0.3))
    cx, cy, yaw = 0.7, -0.3, math.radians(30.0)
    c, s = math.cos(yaw), math.sin(yaw)

    def to_map(px, py):
        return cx + c * px - s * py, cy + s * px + c * py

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
    obs = d.observation(big, MapInfo(res, ox, oy, 0.0), (px, py, 0.4 + yaw), (0.0, 0.0), None, (gx, gy), None, (20.0, 0.3))
    diff = np.abs(obs - ref)
    assert np.median(diff[C.OBS_RAYS]) < 1e-6 and diff[C.OBS_RAYS].max() <= 0.05
    assert diff[C.NUM_RAYS:].max() < 1e-5


def test_closed_loop_reaches_goal():
    d = BennyDecider()
    cases = [((-0.7, 0.1, 0.0), (0.75, 0.15)), ((-0.7, -0.2, 1.5), (0.7, 0.2)), ((0.7, 0.2, 3.0), (-0.7, -0.2)),
             ((0.0, -0.3, 0.0), (0.0, 0.3)), ((-0.8, 0.3, -1.0), (0.2, -0.35)), ((-0.6, -0.7, 0.8), (0.6, 0.7)),
             ((0.0, 0.8, -1.6), (0.1, -0.8))]
    successes = sum(int(run_episode(d, start, goal, verbose=False)[0]) for start, goal in cases)
    assert successes >= len(cases) - 1, f"only {successes}/{len(cases)} synthetic episodes reached the goal"


def test_closed_loop_around_a_book():
    """A standing book (3 x 25 cm) across the straight line from A to B, at several angles."""
    d = BennyDecider()
    successes = 0
    cases = [((0.0, 0.0, 0.015, 0.125),), ((0.0, 0.05, 0.125, 0.015),), ((0.1, -0.05, 0.02, 0.15),)]
    for boxes in cases:
        for start, goal in (((-0.6, 0.0, 0.0), (0.6, 0.0)), ((0.6, 0.1, math.pi), (-0.6, -0.1)),
                            ((0.0, -0.6, math.pi / 2), (0.05, 0.6))):
            successes += int(run_episode(d, start, goal, verbose=False, boxes=boxes)[0])
    assert successes >= 8, f"only {successes}/9 book episodes reached the goal"
