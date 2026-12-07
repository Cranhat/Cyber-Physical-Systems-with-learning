# SPDX-License-Identifier: MIT
"""Closed-loop run of the decider on a synthetic map with perfect command execution.

    python -m benny_nav.deploy.example_offline
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    __package__ = "benny_nav.deploy"  # noqa: A001

from benny_nav.deploy import BennyDecider, MapInfo  # noqa: E402
from benny_nav.deploy import contract as C  # noqa: E402


def _box4(b):
    return (b[0], b[1], b[2], b[2]) if len(b) == 3 else tuple(b)


def synthetic_map(boxes=((0.0, 0.0, 0.10), (0.45, -0.25, 0.08))):
    """6 x 4 m OccupancyGrid-like map, free around the arena, with ``boxes`` given as (x, y, half) or
    (x, y, half_x, half_y) and a wall outside the arena."""
    res = 0.05
    ox, oy = -3.1, -2.05
    h, w = 80, 120
    grid = np.full((h, w), -1, dtype=np.int8)
    jj, ii = np.meshgrid(np.arange(w), np.arange(h))
    cx = ox + (jj + 0.5) * res
    cy = oy + (ii + 0.5) * res
    grid[(np.abs(cx) < 1.2) & (np.abs(cy) < 1.2)] = 0
    for b in boxes:
        bx, by, hx, hy = _box4(b)
        # mark every overlapping cell: a 3 cm book may not contain any cell centre
        grid[(np.abs(cx - bx) < hx + res / 2) & (np.abs(cy - by) < hy + res / 2)] = 100
    grid[(np.abs(cx - 1.6) < 0.05) & (np.abs(cy) < 1.5)] = 100
    return grid, MapInfo(res, ox, oy, 0.0), boxes


def _hits(x, y, boxes) -> bool:
    for b in boxes:
        bx, by, hx, hy = _box4(b)
        if math.hypot(max(abs(x - bx) - hx, 0.0), max(abs(y - by) - hy, 0.0)) < C.COLLISION_RADIUS:
            return True
    return False


def run_episode(decider: BennyDecider, start=(-0.7, 0.1, 0.0), goal=(0.75, 0.15), max_steps=60, verbose=True,
                boxes=None):
    grid, info, boxes = synthetic_map() if boxes is None else synthetic_map(boxes)
    x, y, yaw = start
    decider.reset()
    path = [(x, y)]
    for step in range(max_steps):
        d = decider.decide(grid, info, (x, y, yaw), (0.0, 0.0), None, goal)
        if verbose:
            what = " + ".join(f"{k} {v:+.2f}" for k, v in d.commands) or d.kind
            print(f"step {step:2d}: pose ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):+6.1f} deg) -> {what}")
        if d.kind == "done":
            if verbose:
                print(f"reached the goal after {step} decisions")
            return True, path
        yaw = math.atan2(math.sin(yaw + math.radians(d.rotation_deg)), math.cos(yaw + math.radians(d.rotation_deg)))
        for k in range(1, 11):
            t = d.move_m * k / 10
            if _hits(x + t * math.cos(yaw), y + t * math.sin(yaw), boxes):
                if verbose:
                    print("collision")
                return False, path
        x += d.move_m * math.cos(yaw)
        y += d.move_m * math.sin(yaw)
        path.append((x, y))
        if abs(x) > 0.9 or abs(y) > 0.9:
            if verbose:
                print("left the arena")
            return False, path
    return False, path


if __name__ == "__main__":
    ok, _ = run_episode(BennyDecider())
    print("reached the goal" if ok else "FAILED")
    print("--- a standing book (3 x 25 cm) across the path")
    ok, _ = run_episode(BennyDecider(), start=(-0.6, 0.0, 0.0), goal=(0.6, 0.0), boxes=((0.0, 0.0, 0.015, 0.125),))
    print("reached the goal" if ok else "FAILED")
