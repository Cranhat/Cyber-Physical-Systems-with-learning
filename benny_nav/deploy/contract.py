# SPDX-License-Identifier: MIT
"""Observation / action contract shared by the Isaac Lab training env and the deployment module.

Pure Python (no numpy / torch imports) so that both sides can import it. Changing anything here changes the
policy input and requires re-training.

Frames
------
* **Arena frame**: origin at the centre of the 2.0 x 1.0 m arena, +x along the long side, +y to the left, yaw CCW.
  In simulation the arena frame *is* the map frame. On the real robot the arena rectangle is placed in the SLAM map
  frame by ``config.ARENA_CENTER_X/Y`` / ``ARENA_YAW`` (default: map origin, i.e. the robot starts SLAM at the arena
  centre facing +x).
* **Canonical grid**: an occupancy grid in the arena frame, ``GRID_RES`` cells, covering the arena plus
  ``GRID_MARGIN`` on each side. Values follow ROS ``nav_msgs/OccupancyGrid``: -1 unknown, 0 free, 100 occupied.
  Cell ``(i, j)`` (row ``i`` along +y, column ``j`` along +x) has its centre at
  ``(GRID_ORIGIN_X + (j + 0.5) * GRID_RES, GRID_ORIGIN_Y + (i + 0.5) * GRID_RES)``.

Observation (``OBS_DIM = 82`` float32)
-------------------------------------
``[ rays (72) | goal (3) | heading (2) | velocity (2) | prev_action (3) ]``

* ``rays[k]``: virtual LiDAR range of the ray at ``+k * 5 deg`` **counter-clockwise** from the robot forward axis
  (index 0 = forward, 18 = left, 36 = backward, 54 = right), ray-marched on the arena-masked grid, divided by
  ``RAY_D_MAX`` (range in [RAY_STEP, RAY_D_MAX] -> [0.008, 1]).
* ``goal``: ``(min(dist / GOAL_DIST_SCALE, GOAL_DIST_CLIP), sin psi, cos psi)`` with ``psi`` the goal bearing in the
  robot frame (CCW positive).
* ``heading``: ``(sin yaw, cos yaw)`` of the robot yaw in the arena frame.
* ``velocity``: ``(clip(v / V_NORM), clip(w / W_NORM))`` (``VEL_CLIP``), ~0 at decision time.
* ``prev_action``: one-hot of the previously executed action, all zeros for the first decision.
"""

from __future__ import annotations

import math

# ----------------------------------------------------------------------------------------------- actions
NUM_ACTIONS = 3
ACTION_MOVE = 0  # forward MOVE_STEP_M metres
ACTION_ROTATE_L = 1  # +ROTATE_STEP_DEG (CCW)
ACTION_ROTATE_R = 2  # -ROTATE_STEP_DEG (CW)
ACTION_NAMES = ("MOVE", "ROTATE_L", "ROTATE_R")

# Default step sizes the policy was trained with (the sim config and the deploy config both default to these).
MOVE_STEP_M = 0.15
ROTATE_STEP_DEG = 20.0

# ----------------------------------------------------------------------------------------------- arena / grid
ARENA_SIZE_X = 2.0  # [m]
ARENA_SIZE_Y = 1.0  # [m]
GRID_RES = 0.05  # [m]
GRID_MARGIN = 0.10  # [m] grid border outside the arena (always masked as occupied)
GRID_ORIGIN_X = -ARENA_SIZE_X / 2 - GRID_MARGIN  # [m] lower-left corner of cell (0, 0) in the arena frame
GRID_ORIGIN_Y = -ARENA_SIZE_Y / 2 - GRID_MARGIN
GRID_W = int(round((ARENA_SIZE_X + 2 * GRID_MARGIN) / GRID_RES))  # 44 columns (x)
GRID_H = int(round((ARENA_SIZE_Y + 2 * GRID_MARGIN) / GRID_RES))  # 24 rows (y)

CELL_UNKNOWN = -1
CELL_FREE = 0
CELL_OCCUPIED = 100
OCC_THRESHOLD = 50  # a cell value >= OCC_THRESHOLD stops a ray; unknown (-1) is treated as FREE (optimistic)

# ----------------------------------------------------------------------------------------------- virtual LiDAR
NUM_RAYS = 72
RAY_SPACING_RAD = 2.0 * math.pi / NUM_RAYS  # 5 deg, CCW
RAY_D_MAX = 2.5  # [m] normaliser / max range (arena diagonal ~2.24 m)
RAY_STEP = 0.02  # [m] ray-marching step
RAY_NUM_SAMPLES = int(round(RAY_D_MAX / RAY_STEP))  # 125 samples at RAY_STEP * (1 .. 125)

# ----------------------------------------------------------------------------------------------- other features
GOAL_DIST_SCALE = 2.5  # [m]
GOAL_DIST_CLIP = 2.0  # clip of dist / GOAL_DIST_SCALE
V_NORM = 0.2  # [m/s]
W_NORM = 1.0  # [rad/s]
VEL_CLIP = 2.0

OBS_RAYS = slice(0, NUM_RAYS)
OBS_GOAL = slice(NUM_RAYS, NUM_RAYS + 3)
OBS_HEADING = slice(NUM_RAYS + 3, NUM_RAYS + 5)
OBS_VEL = slice(NUM_RAYS + 5, NUM_RAYS + 7)
OBS_PREV_ACTION = slice(NUM_RAYS + 7, NUM_RAYS + 7 + NUM_ACTIONS)
OBS_DIM = NUM_RAYS + 7 + NUM_ACTIONS  # 82

# ----------------------------------------------------------------------------------------------- task
SUCCESS_RADIUS = 0.15  # [m]
ROBOT_RADIUS = 0.10  # [m] footprint radius used for collision / leaving the arena in training
