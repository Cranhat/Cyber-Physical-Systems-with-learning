# SPDX-License-Identifier: MIT
"""Benny articulation configuration for Isaac Lab."""

from __future__ import annotations

from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg

BENNY_USD_TRAIN = str(Path(__file__).resolve().parent / "benny_train.usda")
"""Benny USD without the RTX OmniLidar prim (used for headless training)."""

WHEEL_RADIUS = 0.016  # [m]
WHEEL_TRACK = 0.164  # [m] between the wheel contact-patch centres
LIDAR_HEIGHT_BODY_Y = 0.087  # [m] above the base_link origin (body +y is up)

# (x, y, z, w) of Rz(90) * Rx(90): the USD body is Y-up with the front caster along body +z; this puts the robot
# upright with its front along world +x at yaw 0.
BODY_TO_FORWARD_X_QUAT = (0.5, 0.5, 0.5, 0.5)
BASE_LINK_HEIGHT = 0.021  # [m] base_link origin above the ground

BENNY_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=BENNY_USD_TRAIN,
        variants={"Physics": "physx"},
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=16,
            solver_velocity_iteration_count=4,
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, BASE_LINK_HEIGHT + 0.004),
        rot=BODY_TO_FORWARD_X_QUAT,
        joint_pos={".*": 0.0},
        joint_vel={".*": 0.0},
    ),
    actuators={
        # The URDF effort limit (5 N*m) makes the 1.9 kg robot pop wheelies; 0.3 keeps the acceleration realistic.
        # The armature stops the very light wheels from chattering.
        "wheels": ImplicitActuatorCfg(
            joint_names_expr=["left_wheel_joint", "right_wheel_joint"],
            joint_effort_limit=0.3,
            armature=5e-5,
            joint_velocity_limit=20.0,
            stiffness=0.0,
            damping=0.1,
        ),
        # Without armature the ~8 g caster rollers spin up to >100 rad/s from contact jitter and tip the robot over.
        "casters": ImplicitActuatorCfg(
            joint_names_expr=[".*caster.*"],
            stiffness=0.0,
            damping=0.01,
            armature=1e-5,
            joint_velocity_limit=100.0,
        ),
    },
)
