# SPDX-License-Identifier: MIT
"""Configuration of the Benny A->B navigation task (Isaac Lab 3.0, direct workflow), map-based macro-action contract.

* Decision = one macro command executed to completion (robot at rest afterwards), exactly like the real robot:
  ``0 MOVE`` (forward ``move_step_m``), ``1 ROTATE_L`` (``+rotate_step_deg``), ``2 ROTATE_R`` (``-rotate_step_deg``).
* Policy input is built ONLY from what the ROS node has: the SLAM occupancy grid (simulated per env on the GPU),
  the SLAM pose, velocity, goal and the previous action (see ``benny_nav/deploy/contract.py``).
* The 2.0 x 1.0 m arena has no physical walls; its boundary exists only in the map (virtual wall).
"""

from __future__ import annotations

import math

from isaaclab_physx.physics import PhysxCfg

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.sim.schemas import UsdPhysicsRigidBodyCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass, replace

from .assets import BENNY_CFG
from .deploy import contract as C

##
# Arena (env frame == arena/map frame: centre at the env origin, long side along +x)
##

ARENA_SIZE_X = C.ARENA_SIZE_X  # [m]
ARENA_SIZE_Y = C.ARENA_SIZE_Y  # [m]

# Obstacle slots: fixed footprints (x, y) [m]; every episode activates a random subset (0..4) with random poses.
OBSTACLE_SIZES: tuple[tuple[float, float], ...] = (
    (0.10, 0.10),
    (0.12, 0.20),
    (0.15, 0.15),
    (0.25, 0.10),
    (0.20, 0.20),
    (0.10, 0.18),
    (0.25, 0.25),
    (0.18, 0.12),
)
OBSTACLE_HEIGHT = 0.20  # [m] taller than the LiDAR plane (~0.108 m)
PARK_Z = -5.0  # inactive obstacles are parked below the ground


def _kinematic_box(
    size: tuple[float, float, float], color: tuple[float, float, float], collision: bool = True
) -> RigidObjectCfg:
    return RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/placeholder",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, PARK_Z)),
        spawn=sim_utils.CuboidCfg(
            size=size,
            rigid_props=UsdPhysicsRigidBodyCfg(rigid_body_enabled=True, kinematic_enabled=True),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=collision) if collision else None,
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color, roughness=0.7),
        ),
    )


def _named(cfg: RigidObjectCfg, name: str) -> RigidObjectCfg:
    cfg.prim_path = f"{{ENV_REGEX_NS}}/{name}"
    return cfg


def _outline(size_xy: tuple[float, float], pos_xy: tuple[float, float], name: str) -> AssetBaseCfg:
    return AssetBaseCfg(
        prim_path=f"{{ENV_REGEX_NS}}/{name}",
        init_state=AssetBaseCfg.InitialStateCfg(pos=(pos_xy[0], pos_xy[1], 0.001)),
        spawn=sim_utils.CuboidCfg(
            size=(size_xy[0], size_xy[1], 0.002),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.1, 0.1, 0.9), roughness=0.9),
        ),
    )


_BOX_COLORS = ((0.8, 0.3, 0.2), (0.8, 0.5, 0.2), (0.7, 0.3, 0.3), (0.8, 0.4, 0.1))


@configclass
class BennyNavSceneCfg(InteractiveSceneCfg):
    """Ground + Benny + kinematic obstacle boxes + goal marker + arena outline (visual only). No walls."""

    ground = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=0.8, dynamic_friction=0.6, restitution=0.0),
        debug_vis=False,
    )

    robot = replace(BENNY_CFG, prim_path="{ENV_REGEX_NS}/Robot")

    box_0 = _named(_kinematic_box((*OBSTACLE_SIZES[0], OBSTACLE_HEIGHT), _BOX_COLORS[0]), "box_0")
    box_1 = _named(_kinematic_box((*OBSTACLE_SIZES[1], OBSTACLE_HEIGHT), _BOX_COLORS[1]), "box_1")
    box_2 = _named(_kinematic_box((*OBSTACLE_SIZES[2], OBSTACLE_HEIGHT), _BOX_COLORS[2]), "box_2")
    box_3 = _named(_kinematic_box((*OBSTACLE_SIZES[3], OBSTACLE_HEIGHT), _BOX_COLORS[3]), "box_3")
    box_4 = _named(_kinematic_box((*OBSTACLE_SIZES[4], OBSTACLE_HEIGHT), _BOX_COLORS[0]), "box_4")
    box_5 = _named(_kinematic_box((*OBSTACLE_SIZES[5], OBSTACLE_HEIGHT), _BOX_COLORS[1]), "box_5")
    box_6 = _named(_kinematic_box((*OBSTACLE_SIZES[6], OBSTACLE_HEIGHT), _BOX_COLORS[2]), "box_6")
    box_7 = _named(_kinematic_box((*OBSTACLE_SIZES[7], OBSTACLE_HEIGHT), _BOX_COLORS[3]), "box_7")

    # Goal B marker (visual only, no collision).
    goal = _named(_kinematic_box((0.10, 0.10, 0.004), (0.1, 0.8, 0.2), collision=False), "goal")

    # Arena outline: flat visual strips on the ground (no collision, invisible to the simulated LiDAR).
    line_n = _outline((ARENA_SIZE_X, 0.01), (0.0, ARENA_SIZE_Y / 2), "line_n")
    line_s = _outline((ARENA_SIZE_X, 0.01), (0.0, -ARENA_SIZE_Y / 2), "line_s")
    line_e = _outline((0.01, ARENA_SIZE_Y), (ARENA_SIZE_X / 2, 0.0), "line_e")
    line_w = _outline((0.01, ARENA_SIZE_Y), (-ARENA_SIZE_X / 2, 0.0), "line_w")

    light = AssetBaseCfg(
        prim_path="/World/Light",
        spawn=sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75)),
    )


@configclass
class BennyNavEnvCfg(DirectRLEnvCfg):
    """Benny A->B navigation on a (simulated) SLAM occupancy grid with macro actions."""

    # --- timing ---
    # motion_model "kinematic" (training default): every RL step teleports the robot by the commanded motion plus the
    # error model (1 physics step per decision). "physics": the wheels are driven by a closed-loop controller for
    # ``physics_step_duration`` seconds of physics per decision (used to validate the kinematic model).
    motion_model: str = "kinematic"
    physics_step_duration: float = 1.4  # [s] RL step duration in physics mode (MOVE 0.15 m takes ~1.05 s)
    max_macro_steps: int = 150  # episode limit [decisions]
    decimation = 1  # set by apply_motion_model()
    episode_length_s = 150 / 120  # set by apply_motion_model()
    action_space = 1  # one number = index of the discrete action (categorical head)
    observation_space = C.OBS_DIM
    state_space = 0

    sim: SimulationCfg = SimulationCfg(dt=1 / 120, render_interval=1, physics=PhysxCfg())
    scene: BennyNavSceneCfg = BennyNavSceneCfg(num_envs=2048, env_spacing=3.0, replicate_physics=True)

    # --- macro actions ---
    move_step_m: float = C.MOVE_STEP_M
    rotate_step_deg: float = C.ROTATE_STEP_DEG

    # --- motion error model (domain randomisation); applied in both motion models ---
    move_scale_std: float = 0.05  # per-command multiplicative distance error (std)
    move_scale_clip: float = 0.10  # ... clipped to +-10 %
    move_scale_bias: float = 0.05  # per-episode multiplicative distance bias, U(-b, b)
    move_lateral_std: float = 0.005  # [m] per-command lateral drift
    move_yaw_std_deg: float = 1.0  # per-command heading change during a MOVE
    move_curvature_bias: float = 0.15  # [rad/m] per-episode systematic curve, U(-b, b)
    rot_scale_std: float = 0.075  # per-command multiplicative rotation error (std)
    rot_scale_clip: float = 0.15
    rot_scale_bias: float = 0.05  # per-episode multiplicative rotation bias, U(-b, b)
    rot_offset_std_deg: float = 1.0  # per-command additive rotation error (std)
    rot_offset_clip_deg: float = 2.0
    rot_offset_bias_deg: float = 1.0  # per-episode additive rotation bias, U(-b, b)
    rot_translation_std: float = 0.003  # [m] centre drift during an in-place rotation

    # --- physics-mode controller (closed loop on the robot's own pose) ---
    ctrl_v_max: float = 0.18  # [m/s]
    ctrl_v_min: float = 0.03  # [m/s]
    ctrl_a_dec: float = 0.5  # [m/s^2] braking profile
    ctrl_w_max: float = 1.2  # [rad/s]
    ctrl_w_min: float = 0.25  # [rad/s]
    ctrl_alpha_dec: float = 4.0  # [rad/s^2]
    ctrl_dist_tol: float = 0.002  # [m]
    ctrl_ang_tol_deg: float = 0.5
    turn_gain: float = 1.3  # wheel-speed multiplier for rotation (caster scrubbing); closed loop, so only affects speed
    wheel_accel_limit: float = 60.0  # [rad/s^2] wheel command ramp (prevents tipping the top-heavy robot)
    right_wheel_sign: float = -1.0  # right_wheel_joint axis is mirrored
    left_wheel_sign: float = 1.0

    # --- simulated SLAM ---
    slam_num_rays: int = 180  # rays per simulated scan used for mapping
    slam_max_range: float = 2.6  # [m]
    slam_range_noise: float = 0.01  # [m]
    slam_p_miss: float = 0.03  # probability that a return is lost
    slam_p_spurious: float = 0.0007  # probability of a phantom return per ray
    slam_p_clear_occupied: float = 0.3  # probability that an occupied cell seen free is cleared
    map_update_prob: float = 0.8  # probability that the map is updated after a decision (else stale map)
    # pre-revealed map at episode start: P(empty, partial, full). Partial = 1..2 extra scans, full = 6 extra scans
    # from random viewpoints (a mapping pass before the run).
    reveal_probs: tuple[float, float, float] = (0.4, 0.3, 0.3)
    reveal_full_views: int = 6
    # map-vs-truth / localisation error of the pose the SLAM uses to write scans and that the policy sees
    pose_bias_xy_std: float = 0.02  # [m] per-episode constant offset (clip 2 std)
    pose_bias_yaw_std_deg: float = 1.0  # per-episode constant yaw offset (clip 2 std)
    map_bias_xy_std: float = 0.02  # [m] independent offset of the pre-revealed (mapping pass) part of the map
    map_bias_yaw_std_deg: float = 1.0
    loc_walk_rho: float = 0.9  # AR(1) localisation error, per decision
    loc_walk_xy_std: float = 0.004  # [m]
    loc_walk_yaw_std_deg: float = 0.3
    obs_pose_xy_std: float = 0.005  # [m] extra jitter of /robot_bridge/pose
    obs_pose_yaw_std_deg: float = 0.5
    obs_heading_std_deg: float = 0.5  # extra jitter of /robot_bridge/heading vs pose yaw
    obs_v_std: float = 0.01  # [m/s] velocity noise (robot is at rest at decision time)
    obs_w_std: float = 0.03  # [rad/s]

    # --- task geometry ---
    robot_radius: float = C.ROBOT_RADIUS  # [m] footprint radius: collision with boxes and leaving the arena
    spawn_margin: float = 0.15  # [m] min distance of start / goal centres from the arena border
    goal_min_dist: float = 0.30  # [m]
    goal_success_radius: float = C.SUCCESS_RADIUS  # [m]
    spawn_box_clearance: float = 0.18  # [m] min distance of start / goal centres from any box surface
    box_gap: float = 0.25  # [m] min gap between the circumscribed circles of two boxes (robot can pass)
    box_center_margin: float = 0.10  # [m] box centres at least this far inside the arena border
    start_at_centre_prob: float = 0.2  # fraction of episodes starting at the arena centre facing +x (demo setup)

    # --- reward ---
    w_progress: float = 5.0  # per metre of (true) distance reduction
    w_success: float = 10.0
    w_failure: float = 10.0  # collision / leaving the arena / tipping over
    w_step: float = 0.05  # per decision
    w_near: float = 0.5  # soft clearance penalty weight (per decision, quadratic, in [0, 1] before weighting)
    d_safe: float = 0.20  # [m] centre-to-obstacle/boundary distance below which w_near applies

    # --- curriculum (level -> (max obstacles, max goal distance)) ---
    curriculum_enabled: bool = True
    curriculum_start_level: int = 0
    curriculum_levels: tuple[tuple[int, float], ...] = ((0, 0.8), (2, 1.2), (3, 1.6), (4, 2.2))
    curriculum_promote_success: float = 0.8
    curriculum_window_episodes: int = 2048

    def apply_motion_model(self) -> None:
        """Derive decimation / render interval / episode length from ``motion_model`` (called by the env)."""
        if self.motion_model == "physics":
            self.decimation = int(math.ceil(self.physics_step_duration / self.sim.dt))
        elif self.motion_model == "kinematic":
            self.decimation = 1
        else:
            raise ValueError(f"unknown motion_model {self.motion_model!r}")
        self.sim.render_interval = self.decimation
        self.episode_length_s = self.max_macro_steps * self.decimation * self.sim.dt

    def play_mode(self):
        """Evaluation: hardest curriculum level, no curriculum progression, few environments."""
        super().play_mode()
        self.scene.num_envs = min(self.scene.num_envs, 16)
        self.curriculum_enabled = False
        self.curriculum_start_level = len(self.curriculum_levels) - 1


__all__ = ["BennyNavEnvCfg", "BennyNavSceneCfg", "OBSTACLE_SIZES", "PARK_Z", "ARENA_SIZE_X", "ARENA_SIZE_Y"]
