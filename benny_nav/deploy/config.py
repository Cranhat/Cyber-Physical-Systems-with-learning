# SPDX-License-Identifier: MIT
"""All tunables of the deployment module in one place (edit here, or pass overrides to ``BennyDecider``).

Values that the policy was TRAINED with (changing them without re-training makes the robot behave differently from
the simulation): MOVE_STEP_M, ROTATE_STEP (in degrees: 20), the arena size. The rest is free to change.
"""

from __future__ import annotations

from pathlib import Path

from . import contract as _C

# ---- model
MODEL_PATH = str(Path(__file__).resolve().parent / "models" / "policy.onnx")

# ---- commands sent to the robot
MOVE_STEP_M = _C.MOVE_STEP_M  # [m] value published on /robot_bridge/move for a MOVE decision (trained: 0.15)
ROTATE_UNIT = "deg"  # "deg" or "rad": unit of the value published on /robot_bridge/rotate
ROTATE_STEP = _C.ROTATE_STEP_DEG  # magnitude of one rotation, in ROTATE_UNIT (trained: 20 deg; use 0.349066 for "rad")
ROTATE_SIGN = +1  # +1: positive value = CCW (left). Set to -1 if the firmware turns clockwise for positive values.

# ---- virtual arena (rectangle in the SLAM map frame). Convention: the robot stands at the arena centre facing +x
# (along the long side) when SLAM starts -> centre (0, 0), yaw 0.
ARENA_CENTER_X = 0.0  # [m] map frame
ARENA_CENTER_Y = 0.0  # [m] map frame
ARENA_YAW_DEG = 0.0  # [deg] direction of the arena's long side (+x of the arena) in the map frame, CCW
ARENA_SIZE_X = _C.ARENA_SIZE_X  # [m] long side (trained: 2.0)
ARENA_SIZE_Y = _C.ARENA_SIZE_Y  # [m] short side (trained: 1.0)

# ---- task
SUCCESS_RADIUS = _C.SUCCESS_RADIUS  # [m] decide() returns ("done", None) when the robot is this close to the goal
