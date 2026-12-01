# SPDX-License-Identifier: MIT
"""Deployment module for the Benny navigation policy (ROS / Isaac / torch independent: numpy + onnxruntime).

See DEPLOY.md (in Polish) for the integration guide.
"""

from . import config, contract
from .decider import BennyDecider, Decision, MapInfo
from .obs_numpy import build_observation, resample_to_arena_grid, virtual_lidar

__all__ = [
    "BennyDecider",
    "Decision",
    "MapInfo",
    "build_observation",
    "config",
    "contract",
    "resample_to_arena_grid",
    "virtual_lidar",
]
