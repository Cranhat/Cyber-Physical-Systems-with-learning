# SPDX-License-Identifier: MIT
"""Configuration of the Benny A->B navigation task. The arena has no physical walls, only a virtual one in the map."""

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

ARENA_SIZE_X = C.ARENA_SIZE_X
ARENA_SIZE_Y = C.ARENA_SIZE_Y

# Box obstacle footprints (x, y) [m]; each episode activates a random subset.
OBSTACLE_SIZES: tuple[tuple[float, float], ...] = (
    (0.10, 0.10),
    (0.12, 0.20),
    (0.15, 0.15),
    (0.25, 0.10),
    (0.20, 0.20),
    (0.10, 0.18),
    (0.25, 0.25),
    (0.18, 0.12),
    (0.03, 0.25),  # 8: standing book
    (0.04, 0.20),  # 9: standing book
    (0.04, 0.60),  # 10: wall / board
    (0.05, 0.80),  # 11: long wall
)
BOOK_SLOTS = (8, 9)
WALL_SLOTS = (10, 11)
CYLINDER_RADII: tuple[float, ...] = (0.05, 0.08)  # [m]
OBSTACLE_HEIGHT = 0.20  # [m] above the LiDAR plane (~0.108 m)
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


def _kinematic_cylinder(radius: float, color: tuple[float, float, float]) -> RigidObjectCfg:
    return RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/placeholder",
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.0, PARK_Z)),
        spawn=sim_utils.CylinderCfg(
            radius=radius,
            height=OBSTACLE_HEIGHT,
            axis="Z",
            rigid_props=UsdPhysicsRigidBodyCfg(rigid_body_enabled=True, kinematic_enabled=True),
            collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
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
    box_8 = _named(_kinematic_box((*OBSTACLE_SIZES[8], OBSTACLE_HEIGHT), (0.2, 0.3, 0.7)), "box_8")
    box_9 = _named(_kinematic_box((*OBSTACLE_SIZES[9], OBSTACLE_HEIGHT), (0.2, 0.3, 0.7)), "box_9")
    box_10 = _named(_kinematic_box((*OBSTACLE_SIZES[10], OBSTACLE_HEIGHT), (0.6, 0.6, 0.6)), "box_10")
    box_11 = _named(_kinematic_box((*OBSTACLE_SIZES[11], OBSTACLE_HEIGHT), (0.6, 0.6, 0.6)), "box_11")
    cyl_0 = _named(_kinematic_cylinder(CYLINDER_RADII[0], (0.3, 0.6, 0.3)), "cyl_0")
    cyl_1 = _named(_kinematic_cylinder(CYLINDER_RADII[1], (0.3, 0.6, 0.3)), "cyl_1")

    goal = _named(_kinematic_box((0.10, 0.10, 0.004), (0.1, 0.8, 0.2), collision=False), "goal")

    # visual only: no collision, invisible to the simulated LiDAR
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
    # "kinematic" (training): the robot is teleported by the commanded motion plus the error model.
    # "physics": a closed-loop wheel controller drives it for physics_step_duration (validates the kinematic model).
    motion_model: str = "kinematic"
    physics_step_duration: float = 8.0  # [s] covers the slowest decision (~210 deg + 0.55 m takes ~6.5 s)
    max_macro_steps: int = 150  # episode limit [decisions]
    decimation = 1  # set by apply_motion_model()
    episode_length_s = 150 / 120  # set by apply_motion_model()
    action_space = C.ACTION_DIM
    observation_space = C.OBS_DIM
    state_space = 0

    sim: SimulationCfg = SimulationCfg(dt=1 / 120, render_interval=1, physics=PhysxCfg())
    scene: BennyNavSceneCfg = BennyNavSceneCfg(num_envs=2048, env_spacing=3.0, replicate_physics=True)

    # Real time of a decision [s], used only for the time cost:
    # t = time_decision + [rotate] (time_command + time_rot_base + |deg| * time_rot_per_deg)
    #                   + [move]   (time_command + time_move_base + m * time_move_per_m)
    # A no-op costs time_decision + time_noop. scripts/measure_action_times.py fits these on the robot.
    time_decision: float = 0.3
    time_command: float = 0.3
    time_rot_base: float = 0.4
    time_rot_per_deg: float = 1.0 / 60.0
    time_move_base: float = 1.2
    time_move_per_m: float = 1.0 / 0.15
    time_noop: float = 0.5

    # Motion error model. *_std / *_clip: per command; *_bias: per episode, U(-b, b).
    move_scale_std: float = 0.05  # multiplicative
    move_scale_clip: float = 0.10
    move_scale_bias: float = 0.05
    move_ref_m: float = 0.15  # [m] lateral / yaw errors are given for this distance, scaled by sqrt(d / move_ref_m)
    move_lateral_std: float = 0.005  # [m]
    move_yaw_std_deg: float = 1.0
    move_curvature_bias: float = 0.15  # [rad/m]
    rot_scale_std: float = 0.075  # multiplicative
    rot_scale_clip: float = 0.15
    rot_scale_bias: float = 0.05
    rot_offset_std_deg: float = 1.0  # additive
    rot_offset_clip_deg: float = 2.0
    rot_offset_bias_deg: float = 1.0
    rot_translation_std: float = 0.003  # [m] centre drift during an in-place rotation

    # physics-mode controller
    ctrl_v_max: float = 0.18  # [m/s]
    ctrl_v_min: float = 0.03  # [m/s]
    ctrl_a_dec: float = 0.5  # [m/s^2]
    ctrl_w_max: float = 1.2  # [rad/s]
    ctrl_w_min: float = 0.25  # [rad/s]
    ctrl_alpha_dec: float = 4.0  # [rad/s^2]
    ctrl_dist_tol: float = 0.002  # [m]
    ctrl_ang_tol_deg: float = 0.5
    turn_gain: float = 1.3  # compensates caster scrubbing when turning
    wheel_accel_limit: float = 60.0  # [rad/s^2] keeps the top-heavy robot from tipping
    right_wheel_sign: float = -1.0  # mirrored joint axis
    left_wheel_sign: float = 1.0

    # simulated SLAM
    slam_num_rays: int = 180
    slam_max_range: float = 3.0  # [m]
    slam_range_noise: float = 0.01  # [m]
    slam_p_miss: float = 0.03
    slam_p_spurious: float = 0.0007
    slam_p_clear_occupied: float = 0.3
    map_update_prob: float = 0.7  # otherwise the map stays stale for that decision
    # add the current scan's returns to the map before building the observation (the deploy module does the same)
    scan_overlay: bool = True
    scan_overlay_rays: int = 360
    # map at episode start: P(empty, partial = 1..2 scans, full = reveal_full_views scans from random viewpoints)
    reveal_probs: tuple[float, float, float] = (0.4, 0.3, 0.3)
    reveal_full_views: int = 6
    # localisation error; per-episode biases are clipped to 2 std
    pose_bias_xy_std: float = 0.02  # [m]
    pose_bias_yaw_std_deg: float = 1.0
    map_bias_xy_std: float = 0.02  # [m] separate offset of the pre-revealed part of the map
    map_bias_yaw_std_deg: float = 1.0
    loc_walk_rho: float = 0.9  # AR(1) per decision
    loc_walk_xy_std: float = 0.004  # [m]
    loc_walk_yaw_std_deg: float = 0.3
    obs_pose_xy_std: float = 0.005  # [m]
    obs_pose_yaw_std_deg: float = 0.5
    obs_heading_std_deg: float = 0.5
    obs_v_std: float = 0.01  # [m/s]
    obs_w_std: float = 0.03  # [rad/s]

    # task geometry (distances are from the robot centre)
    collision_radius: float = C.COLLISION_RADIUS
    boundary_radius: float = C.ROBOT_RADIUS
    spawn_margin: float = 0.15  # [m] start / goal from the arena border
    goal_min_dist: float = 0.30  # [m]
    goal_success_radius: float = C.SUCCESS_RADIUS
    spawn_box_clearance: float = 0.22  # [m] start / goal from any obstacle surface
    box_gap: float = 0.30  # [m] min gap between unclustered obstacles (passable)
    cluster_gap: float = 0.08  # [m] max gap inside a cluster (impassable)
    cluster_prob: float = 0.3
    box_center_margin: float = 0.10  # [m] obstacle centres from the arena border
    start_at_centre_prob: float = 0.2  # start at the centre facing +x, like the real demo
    reach_check: bool = True  # drop obstacles, last placed first, until the goal is reachable
    # P(random, book, wall, cluster). Scenarios put a book / 0.6 m wall / wall + 2 boxes across the middle of a
    # scenario_dist long A-B segment, plus up to scenario_max_extra random obstacles.
    scenario_probs: tuple[float, float, float, float] = (0.85, 0.05, 0.05, 0.05)
    scenario_dist: float = 1.2  # [m]
    scenario_max_extra: int = 2

    # reward
    w_progress: float = 5.0  # per metre
    w_success: float = 10.0
    w_failure: float = 15.0
    w_time: float = 0.03  # per second of the time model above
    w_near: float = 1.5  # quadratic, 0 at d_safe, 1 at collision_radius
    d_safe: float = 0.27  # [m]
    w_near_boundary: float = 0.5
    d_safe_boundary: float = 0.18  # [m]

    curriculum_enabled: bool = True
    curriculum_start_level: int = 0
    # (max obstacles, max goal distance [m]) per level
    curriculum_levels: tuple[tuple[int, float], ...] = ((0, 0.8), (2, 1.4), (4, 2.0), (6, 2.4), (8, 2.6))
    curriculum_promote_success: float = 0.8
    curriculum_window_episodes: int = 2048

    def apply_motion_model(self) -> None:
        if self.motion_model == "physics":
            self.decimation = int(math.ceil(self.physics_step_duration / self.sim.dt))
        elif self.motion_model == "kinematic":
            self.decimation = 1
        else:
            raise ValueError(f"unknown motion_model {self.motion_model!r}")
        self.sim.render_interval = self.decimation
        self.episode_length_s = self.max_macro_steps * self.decimation * self.sim.dt

    def play_mode(self):
        super().play_mode()
        self.scene.num_envs = min(self.scene.num_envs, 16)
        self.curriculum_enabled = False
        self.curriculum_start_level = len(self.curriculum_levels) - 1


__all__ = [
    "BennyNavEnvCfg",
    "BennyNavSceneCfg",
    "OBSTACLE_SIZES",
    "CYLINDER_RADII",
    "BOOK_SLOTS",
    "WALL_SLOTS",
    "PARK_Z",
    "ARENA_SIZE_X",
    "ARENA_SIZE_Y",
]
