# SPDX-License-Identifier: MIT
"""Observation / action contract shared by training and deployment. Changing anything here requires re-training.

Frames
------
* **Arena frame**: origin at the arena centre, +x = robot heading at SLAM start, yaw CCW. In simulation it is the map
  frame; on the robot it is placed in the map by ``config.ARENA_CENTER_X/Y`` / ``ARENA_YAW_DEG``.
* **Canonical grid**: an occupancy grid in the arena frame, ``GRID_RES`` cells, covering the arena plus
  ``GRID_MARGIN`` on each side. Values follow ROS ``nav_msgs/OccupancyGrid``: -1 unknown, 0 free, 100 occupied.
  Cell ``(i, j)`` (row ``i`` along +y, column ``j`` along +x) has its centre at
  ``(GRID_ORIGIN_X + (j + 0.5) * GRID_RES, GRID_ORIGIN_Y + (i + 0.5) * GRID_RES)``.

Actions (continuous, ``ACTION_DIM = 2``)
-------------------------------------
The policy outputs ``(a_rot, a_move)``, clipped to [-1, 1]. One decision = rotate in place by
``a_rot * ROTATE_MAX_DEG`` (CCW positive), then drive forward ``(a_move + 1) / 2 * MOVE_MAX_M``. A rotation smaller than
``ROTATE_MIN_DEG`` or a move shorter than ``MOVE_MIN_M`` is not executed (``action_to_command``).

Observation (``OBS_DIM = 81`` float32)
-------------------------------------
``[ rays (72) | goal (3) | heading (2) | velocity (2) | previous action (2) ]``

* The rays are cast on: SLAM map + the returns of the latest scan (scan overlay) -> occupied cells inside the arena
  dilated by ``INFLATE_CELLS`` -> everything outside the arena set to occupied (virtual wall).
* ``rays[k]``: virtual LiDAR range of the ray at ``+k * 5 deg`` **counter-clockwise** from the robot forward axis
  (index 0 = forward, 18 = left, 36 = backward, 54 = right), divided by ``RAY_D_MAX``.
* ``goal``: ``(min(dist / GOAL_DIST_SCALE, GOAL_DIST_CLIP), sin psi, cos psi)`` with ``psi`` the goal bearing in the
  robot frame (CCW positive).
* ``heading``: ``(sin yaw, cos yaw)`` of the robot yaw in the arena frame.
* ``velocity``: ``(clip(v / V_NORM), clip(w / W_NORM))`` (``VEL_CLIP``), ~0 at decision time.
* ``previous action``: the executed rotation / ROTATE_MAX_DEG and move / MOVE_MAX_M (after the dead zones and the
  safety filter); zeros for the first decision of a goal.

The policy is recurrent: its hidden state is kept between decisions and reset for a new goal.
"""

from __future__ import annotations

import math

ACTION_DIM = 2
ROTATE_MAX_DEG = 180.0
MOVE_MAX_M = 0.50  # short, because the robot drives blind
ROTATE_MIN_DEG = 2.0  # firmware tolerance is 1 deg
MOVE_MIN_M = 0.03


def action_to_command(a_rot: float, a_move: float) -> tuple[float, float]:
    """Policy output -> (rotation [deg, CCW], forward distance [m]); 0 = that command is not executed."""
    a_rot = min(max(float(a_rot), -1.0), 1.0)
    a_move = min(max(float(a_move), -1.0), 1.0)
    rot = a_rot * ROTATE_MAX_DEG
    dist = 0.5 * (a_move + 1.0) * MOVE_MAX_M
    if abs(rot) < ROTATE_MIN_DEG:
        rot = 0.0
    if dist < MOVE_MIN_M:
        dist = 0.0
    return rot, dist


ARENA_SIZE_X = 2.0  # [m]
ARENA_SIZE_Y = 2.0  # [m]
GRID_RES = 0.05  # [m]
GRID_MARGIN = 0.10  # [m] always masked as occupied
GRID_ORIGIN_X = -ARENA_SIZE_X / 2 - GRID_MARGIN  # lower-left corner of cell (0, 0)
GRID_ORIGIN_Y = -ARENA_SIZE_Y / 2 - GRID_MARGIN
GRID_W = int(round((ARENA_SIZE_X + 2 * GRID_MARGIN) / GRID_RES))
GRID_H = int(round((ARENA_SIZE_Y + 2 * GRID_MARGIN) / GRID_RES))

CELL_UNKNOWN = -1
CELL_FREE = 0
CELL_OCCUPIED = 100
OCC_THRESHOLD = 50  # unknown (-1) counts as free

NUM_RAYS = 72
RAY_SPACING_RAD = 2.0 * math.pi / NUM_RAYS
RAY_D_MAX = 3.0  # [m] > arena diagonal
RAY_STEP = 0.02  # [m]
RAY_NUM_SAMPLES = int(round(RAY_D_MAX / RAY_STEP))
INFLATE_CELLS = 1
SCAN_MIN_RANGE = 0.10  # [m] closer returns are the robot body / noise

GOAL_DIST_SCALE = 3.0  # [m]
GOAL_DIST_CLIP = 2.0  # clip of dist / GOAL_DIST_SCALE
V_NORM = 0.2  # [m/s]
W_NORM = 1.0  # [rad/s]
VEL_CLIP = 2.0

OBS_RAYS = slice(0, NUM_RAYS)
OBS_GOAL = slice(NUM_RAYS, NUM_RAYS + 3)
OBS_HEADING = slice(NUM_RAYS + 3, NUM_RAYS + 5)
OBS_VEL = slice(NUM_RAYS + 5, NUM_RAYS + 7)
OBS_PREV_ACTION = slice(NUM_RAYS + 7, NUM_RAYS + 7 + ACTION_DIM)
OBS_DIM = NUM_RAYS + 7 + ACTION_DIM

SUCCESS_RADIUS = 0.15  # [m]
ROBOT_RADIUS = 0.10  # [m] circumscribed footprint
COLLISION_RADIUS = 0.12  # [m] robot centre to obstacle surface; ROBOT_RADIUS + 2 cm margin
