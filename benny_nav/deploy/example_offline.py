# SPDX-License-Identifier: MIT
"""Offline closed-loop example of the deployment module on a synthetic SLAM map (no ROS, no simulator).

    python -m benny_nav.deploy.example_offline          # from the repo root (needs numpy + onnxruntime)

The "robot" executes every returned command perfectly; the map is a synthetic ``OccupancyGrid`` (like the one from
slam_toolbox: origin far from the arena, 0.05 m cells) with two boxes inside the 2 x 1 m arena.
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


def synthetic_map(boxes=((0.0, 0.0, 0.10), (0.45, -0.25, 0.08))):
    """OccupancyGrid-like map: 6 x 4 m, origin (-3.1, -2.05), everything inside +-1.2 x +-0.7 m free (seen), the rest
    unknown, plus square boxes (centre x, centre y, half size) and a room wall far outside the arena."""
    res = 0.05
    ox, oy = -3.1, -2.05
    h, w = 80, 120
    grid = np.full((h, w), -1, dtype=np.int8)
    jj, ii = np.meshgrid(np.arange(w), np.arange(h))
    cx = ox + (jj + 0.5) * res
    cy = oy + (ii + 0.5) * res
    grid[(np.abs(cx) < 1.2) & (np.abs(cy) < 0.7)] = 0
    for bx, by, hs in boxes:
        grid[(np.abs(cx - bx) <= hs) & (np.abs(cy - by) <= hs)] = 100
    grid[(np.abs(cx - 1.6) < 0.05) & (np.abs(cy) < 1.5)] = 100  # something outside the arena (ignored: masked)
    return grid, MapInfo(res, ox, oy, 0.0), boxes


def run_episode(decider: BennyDecider, start=(-0.7, 0.1, 0.0), goal=(0.75, 0.15), max_steps=80, verbose=True):
    grid, info, boxes = synthetic_map()
    x, y, yaw = start
    decider.reset()
    path = [(x, y)]
    for step in range(max_steps):
        kind, value = decider.decide(grid, info, (x, y, yaw), (0.0, 0.0), None, goal)
        if verbose:
            print(f"step {step:2d}: pose ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):+6.1f} deg) -> {kind} {value}")
        if kind == "done":
            return True, path
        if kind == "move":
            x += value * math.cos(yaw)
            y += value * math.sin(yaw)
        else:
            ang = value if decider.cfg["ROTATE_UNIT"] == "rad" else math.radians(value)
            yaw = math.atan2(math.sin(yaw + decider.cfg["ROTATE_SIGN"] * ang), math.cos(yaw + decider.cfg["ROTATE_SIGN"] * ang))
        path.append((x, y))
        if abs(x) > 0.9 or abs(y) > 0.4:
            if verbose:
                print("left the arena")
            return False, path
        for bx, by, hs in boxes:
            dx = max(abs(x - bx) - hs, 0.0)
            dy = max(abs(y - by) - hs, 0.0)
            if math.hypot(dx, dy) < 0.10:
                if verbose:
                    print("collision")
                return False, path
    return False, path


if __name__ == "__main__":
    ok, _ = run_episode(BennyDecider())
    print("reached the goal" if ok else "FAILED")
