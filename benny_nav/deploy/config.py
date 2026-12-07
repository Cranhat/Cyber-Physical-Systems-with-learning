# SPDX-License-Identifier: MIT
"""Deployment settings (overridable via ``BennyDecider(**overrides)``). Training-time constants live in contract.py."""

from __future__ import annotations

from pathlib import Path

from . import contract as _C

MODEL_PATH = str(Path(__file__).resolve().parent / "models" / "policy.onnx")

ROTATE_UNIT = "deg"  # unit of /robot_bridge/rotate: "deg" or "rad"
ROTATE_SIGN = +1  # -1 if the firmware turns clockwise for positive values

# Arena rectangle in the SLAM map frame. Default: SLAM started with the robot at the arena centre facing +x.
ARENA_CENTER_X = 0.0  # [m]
ARENA_CENTER_Y = 0.0  # [m]
ARENA_YAW_DEG = 0.0  # [deg] CCW
ARENA_SIZE_X = _C.ARENA_SIZE_X
ARENA_SIZE_Y = _C.ARENA_SIZE_Y

SUCCESS_RADIUS = _C.SUCCESS_RADIUS

SCAN_OVERLAY = True  # the policy was trained with it; disable only in tests

# The safety filter shortens the forward move so the robot centre stays SAFETY_RADIUS from every occupied cell centre
# ahead. A cell centre can be up to 3.5 cm from the obstacle surface, so 0.11 m still lets the robot through the
# narrowest 0.30 m gap used in training.
SAFETY_FILTER = True
SAFETY_RADIUS = 0.11  # [m]
SAFETY_MAX_BLOCKED = 12  # give up after this many decisions in a row without a move
