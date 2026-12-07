# SPDX-License-Identifier: MIT
"""Benny A->B navigation env. One RL step = one decision: rotate in place, then drive forward, robot at rest after.

The env frame, arena frame and map frame coincide (arena centre at the env origin).
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import torch
import warp as wp

from isaaclab.envs import DirectRLEnv
from isaaclab.utils.math import quat_apply, quat_mul

from .assets import BASE_LINK_HEIGHT, BODY_TO_FORWARD_X_QUAT, WHEEL_RADIUS, WHEEL_TRACK
from .benny_nav_env_cfg import (
    BOOK_SLOTS,
    CYLINDER_RADII,
    OBSTACLE_HEIGHT,
    OBSTACLE_SIZES,
    PARK_Z,
    WALL_SLOTS,
    BennyNavEnvCfg,
)
from .deploy import contract as C
from .obs_torch import VirtualLidar, build_observation
from .sim_slam import Obstacles, SlamGridSim, boundary_distance, point_obstacle_distance, wrap_to_pi

_DEG = math.pi / 180.0
_ROBOT_Z = BASE_LINK_HEIGHT + 0.004
_FAR = 100.0  # [m] where unused outline points are moved

SCENARIO_RANDOM, SCENARIO_BOOK, SCENARIO_WALL, SCENARIO_CLUSTER = 0, 1, 2, 3
SCENARIO_NAMES = ("random", "book", "wall", "cluster")


def _yaw_quat(yaw: torch.Tensor) -> torch.Tensor:
    half = 0.5 * yaw
    zeros = torch.zeros_like(yaw)
    return torch.stack([zeros, zeros, torch.sin(half), torch.cos(half)], dim=-1)


def _clipped_normal(shape, std: float, clip: float, device) -> torch.Tensor:
    return (std * torch.randn(shape, device=device)).clamp(-clip, clip)


def _uniform(shape, half: float, device) -> torch.Tensor:
    return (torch.rand(shape, device=device) * 2.0 - 1.0) * half


def _box_perimeter(hx: float, hy: float, spacing: float = 0.04) -> torch.Tensor:
    """(P, 2) outline points of a box (box frame), at most ``spacing`` apart."""
    pts = []
    for (x0, y0), (x1, y1) in (((-hx, -hy), (hx, -hy)), ((hx, -hy), (hx, hy)), ((hx, hy), (-hx, hy)),
                               ((-hx, hy), (-hx, -hy))):
        k = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / spacing)))
        t = torch.arange(k, dtype=torch.float32) / k
        pts.append(torch.stack([x0 + (x1 - x0) * t, y0 + (y1 - y0) * t], dim=-1))
    return torch.cat(pts, dim=0)


def _circle_perimeter(r: float, spacing: float = 0.04) -> torch.Tensor:
    k = max(8, int(math.ceil(2 * math.pi * r / spacing)))
    a = torch.arange(k, dtype=torch.float32) * (2 * math.pi / k)
    return torch.stack([r * torch.cos(a), r * torch.sin(a)], dim=-1)


class BennyNavEnv(DirectRLEnv):
    cfg: BennyNavEnvCfg

    def __init__(self, cfg: BennyNavEnvCfg, render_mode: str | None = None, **kwargs):
        cfg.apply_motion_model()
        super().__init__(cfg, render_mode, **kwargs)
        self._physics = cfg.motion_model == "physics"

        self._robot = self.scene["robot"]
        self._goal_obj = self.scene["goal"]
        self._boxes = [self.scene[f"box_{i}"] for i in range(len(OBSTACLE_SIZES))]
        self._cyls = [self.scene[f"cyl_{i}"] for i in range(len(CYLINDER_RADII))]

        wheel_ids, _ = self._robot.find_joints(["left_wheel_joint", "right_wheel_joint"], preserve_order=True)
        self._wheel_ids = torch.tensor(wheel_ids, device=self.device)

        dev = self.device
        n = self.num_envs
        nb = len(OBSTACLE_SIZES)
        nc = len(CYLINDER_RADII)
        self._nb, self._nc = nb, nc
        self._all_ids = torch.arange(n, device=dev)
        self._wheel_sign = torch.tensor([cfg.left_wheel_sign, cfg.right_wheel_sign], device=dev)
        self._forward_body = torch.tensor([[0.0, 0.0, 1.0]], device=dev)
        self._up_body = torch.tensor([[0.0, 1.0, 0.0]], device=dev)
        self._q_nominal = torch.tensor([BODY_TO_FORWARD_X_QUAT], device=dev)

        self._box_h = (0.5 * torch.tensor(OBSTACLE_SIZES, device=dev)).unsqueeze(0).expand(n, nb, 2).contiguous()
        self._box_c = torch.zeros(n, nb, 2, device=dev)
        self._box_yaw = torch.zeros(n, nb, device=dev)
        self._box_active = torch.zeros(n, nb, dtype=torch.bool, device=dev)
        self._cyl_r = torch.tensor(CYLINDER_RADII, device=dev).unsqueeze(0).expand(n, nc).contiguous()
        self._cyl_c = torch.zeros(n, nc, 2, device=dev)
        self._cyl_active = torch.zeros(n, nc, dtype=torch.bool, device=dev)
        # per slot, boxes first: circumscribed radius and local outline points
        self._slot_r = torch.cat([torch.linalg.norm(self._box_h[0], dim=-1), self._cyl_r[0]])
        outlines = [_box_perimeter(hx, hy) for hx, hy in (0.5 * torch.tensor(OBSTACLE_SIZES)).tolist()]
        outlines += [_circle_perimeter(r) for r in CYLINDER_RADII]
        self._outline = [o.to(dev) for o in outlines]
        self._outline_slot = torch.cat([torch.full((len(o),), k, device=dev) for k, o in enumerate(outlines)])
        self._outline_local = torch.cat(self._outline, dim=0)  # (P_all, 2)

        # cell centres for the reachability check
        jj = torch.arange(C.GRID_W, device=dev, dtype=torch.float32)
        ii = torch.arange(C.GRID_H, device=dev, dtype=torch.float32)
        cy, cx = torch.meshgrid(C.GRID_ORIGIN_Y + (ii + 0.5) * C.GRID_RES, C.GRID_ORIGIN_X + (jj + 0.5) * C.GRID_RES,
                                indexing="ij")
        self._cell_xy = torch.stack([cx, cy], dim=-1).reshape(-1, 2)  # (H*W, 2)

        self._pose = torch.zeros(n, 3, device=dev)  # true (x, y, yaw)
        self._goal = torch.zeros(n, 2, device=dev)
        self._last_act = torch.zeros(n, 2, device=dev)  # (rotation [deg], move [m])
        self._step_time = torch.zeros(n, device=dev)  # [s]
        self._path_clear = torch.ones(n, device=dev)  # min clearance along the last move
        self._dist = torch.zeros(n, device=dev)
        self._dist_prev = torch.zeros(n, device=dev)
        self._clear_obs = torch.ones(n, device=dev)
        self._clear_bnd = torch.ones(n, device=dev)
        self._path_collision = torch.zeros(n, dtype=torch.bool, device=dev)
        self._scenario = torch.zeros(n, dtype=torch.long, device=dev)
        self._ep_min_clear = torch.full((n,), 10.0, device=dev)
        self._ep_time = torch.zeros(n, device=dev)

        self._ep_move_scale = torch.zeros(n, device=dev)
        self._ep_curv = torch.zeros(n, device=dev)
        self._ep_rot_scale = torch.zeros(n, device=dev)
        self._ep_rot_off = torch.zeros(n, device=dev)

        self._pose_bias = torch.zeros(n, 3, device=dev)
        self._loc_err = torch.zeros(n, 3, device=dev)
        self._believed = torch.zeros(n, 3, device=dev)
        self._obs_pose = torch.zeros(n, 3, device=dev)
        self._slam = SlamGridSim(n, dev, num_rays=cfg.slam_num_rays, max_range=cfg.slam_max_range)
        self._vlidar = VirtualLidar(dev)

        # physics-mode controller
        self._cmd_phase = torch.zeros(n, dtype=torch.long, device=dev)  # 0 rotate, 1 move, 2 done
        self._cmd_rot = torch.zeros(n, device=dev)  # [rad]
        self._cmd_dist = torch.zeros(n, device=dev)  # [m]
        self._cmd_curv = torch.zeros(n, device=dev)  # [rad/m]
        self._cmd_turned = torch.zeros(n, device=dev)  # [rad] unwrapped
        self._cmd_prev_yaw = torch.zeros(n, device=dev)
        self._cmd_start = torch.zeros(n, 3, device=dev)
        self._cmd_active = torch.zeros(n, dtype=torch.bool, device=dev)
        self._wheel_targets = torch.zeros(n, 2, device=dev)
        self._wheel_cmd = torch.zeros(n, 2, device=dev)

        # set in _get_dones
        self._success = torch.zeros(n, dtype=torch.bool, device=dev)
        self._collision = torch.zeros(n, dtype=torch.bool, device=dev)
        self._out_of_bounds = torch.zeros(n, dtype=torch.bool, device=dev)
        self._fell = torch.zeros(n, dtype=torch.bool, device=dev)
        self._episode_valid = torch.zeros(n, dtype=torch.bool, device=dev)  # False before the first reset
        self._reveal_mode = torch.zeros(n, dtype=torch.long, device=dev)  # 0 empty, 1 partial, 2 full

        self._level = int(max(0, min(cfg.curriculum_start_level, len(cfg.curriculum_levels) - 1)))
        self._cur_successes = 0
        self._cur_episodes = 0

    def _robot_state(self) -> dict[str, torch.Tensor]:
        data = self._robot.data
        quat = data.root_quat_w.torch
        pos = data.root_pos_w.torch
        fwd = quat_apply(quat, self._forward_body.expand(self.num_envs, 3))
        up = quat_apply(quat, self._up_body.expand(self.num_envs, 3))
        lin_vel = data.root_lin_vel_w.torch
        ang_vel = data.root_ang_vel_w.torch
        return {
            "xy": pos[:, :2] - self.scene.env_origins[:, :2],
            "yaw": torch.atan2(fwd[:, 1], fwd[:, 0]),
            "up_z": up[:, 2],
            "v_fwd": (lin_vel[:, :2] * fwd[:, :2]).sum(dim=-1) / fwd[:, :2].norm(dim=-1).clamp(min=1e-6),
            "w_z": ang_vel[:, 2],
        }

    def _write_robot_pose(self, env_ids: torch.Tensor, pose: torch.Tensor) -> None:
        n = env_ids.numel()
        origins = self.scene.env_origins[env_ids]
        pos = torch.cat([origins[:, :2] + pose[:, :2], torch.full((n, 1), _ROBOT_Z, device=self.device)], dim=-1)
        quat = quat_mul(_yaw_quat(pose[:, 2]), self._q_nominal.expand(n, 4))
        self._robot.write_root_pose_to_sim_index(root_pose=torch.cat([pos, quat], dim=-1), env_ids=env_ids)
        self._robot.write_root_velocity_to_sim_index(root_velocity=torch.zeros(n, 6, device=self.device), env_ids=env_ids)

    def _obstacles(self, ids: torch.Tensor | None = None) -> Obstacles:
        obs = Obstacles(self._box_c, self._box_h, self._box_yaw, self._box_active, self._cyl_c, self._cyl_r,
                        self._cyl_active)
        return obs if ids is None else obs.select(ids)

    def _box_distance(self, xy: torch.Tensor, ids: torch.Tensor | None = None) -> torch.Tensor:
        return point_obstacle_distance(xy, self._obstacles(ids))

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        cfg = self.cfg
        dev = self.device
        n = self.num_envs
        a = actions.reshape(n, -1)[:, :2].clamp(-1.0, 1.0)
        rot_deg = a[:, 0] * C.ROTATE_MAX_DEG
        dist = 0.5 * (a[:, 1] + 1.0) * C.MOVE_MAX_M
        rot_deg = torch.where(rot_deg.abs() < C.ROTATE_MIN_DEG, torch.zeros_like(rot_deg), rot_deg)
        dist = torch.where(dist < C.MOVE_MIN_M, torch.zeros_like(dist), dist)
        do_rot = rot_deg != 0.0
        do_move = dist > 0.0
        self._last_act = torch.stack([rot_deg, dist], dim=-1)
        t = cfg.time_decision + do_rot.float() * (cfg.time_command + cfg.time_rot_base + rot_deg.abs() * cfg.time_rot_per_deg)
        t = t + do_move.float() * (cfg.time_command + cfg.time_move_base + dist * cfg.time_move_per_m)
        self._step_time = torch.where(do_rot | do_move, t, torch.full_like(t, cfg.time_decision + cfg.time_noop))
        self._ep_time += self._step_time

        # motion error model
        d_cmd = dist * (1.0 + _clipped_normal(n, cfg.move_scale_std, cfg.move_scale_clip, dev) + self._ep_move_scale)
        noise_scale = torch.sqrt(dist / cfg.move_ref_m)
        curv = self._ep_curv + cfg.move_yaw_std_deg * _DEG * noise_scale * torch.randn(n, device=dev) / dist.clamp(min=1e-3)
        rot_cmd = rot_deg * _DEG * (1.0 + _clipped_normal(n, cfg.rot_scale_std, cfg.rot_scale_clip, dev) + self._ep_rot_scale) + (
            _clipped_normal(n, cfg.rot_offset_std_deg, cfg.rot_offset_clip_deg, dev) + self._ep_rot_off
        ) * _DEG
        rot_cmd = torch.where(do_rot, rot_cmd, torch.zeros_like(rot_cmd))
        d_cmd = torch.where(do_move, d_cmd, torch.zeros_like(d_cmd))

        if self._physics:
            s = self._robot_state()
            self._cmd_start = torch.cat([s["xy"], s["yaw"].unsqueeze(-1)], dim=-1)
            self._cmd_rot = rot_cmd
            self._cmd_dist = d_cmd
            self._cmd_curv = curv
            self._cmd_phase = torch.where(do_rot, 0, torch.where(do_move, 1, 2))
            self._cmd_turned.zero_()
            self._cmd_prev_yaw = s["yaw"].clone()
            self._cmd_active[:] = True
            return

        x, y, yaw = self._pose[:, 0], self._pose[:, 1], self._pose[:, 2]
        x = x + torch.where(do_rot, cfg.rot_translation_std * torch.randn(n, device=dev), torch.zeros_like(x))
        y = y + torch.where(do_rot, cfg.rot_translation_std * torch.randn(n, device=dev), torch.zeros_like(y))
        yaw = wrap_to_pi(yaw + rot_cmd)
        dyaw_move = curv * d_cmd
        head_mid = yaw + 0.5 * dyaw_move
        lat = torch.where(do_move, cfg.move_lateral_std * noise_scale * torch.randn(n, device=dev), torch.zeros_like(x))
        end_x = x + d_cmd * torch.cos(head_mid) - lat * torch.sin(yaw)
        end_y = y + d_cmd * torch.sin(head_mid) + lat * torch.cos(yaw)
        new_yaw = wrap_to_pi(yaw + dyaw_move)

        # swept-path collision check, samples <= 4 cm apart; stop at the first contact
        start = torch.stack([x, y], dim=-1)
        end = torch.stack([end_x, end_y], dim=-1)
        frac = torch.arange(0, 13, device=dev, dtype=torch.float32) / 12.0
        pts = start.unsqueeze(1) + frac.view(1, -1, 1) * (end - start).unsqueeze(1)  # (N, 13, 2)
        d_obs = self._box_distance(pts)  # (N, 13)
        self._path_clear = d_obs.min(dim=-1).values
        hit = d_obs < cfg.collision_radius
        any_hit = hit.any(dim=-1)
        first = torch.argmax(hit.to(torch.uint8), dim=-1)
        stop_xy = pts[torch.arange(n, device=dev), first]
        self._path_collision = any_hit
        final_xy = torch.where(any_hit.unsqueeze(-1), stop_xy, end)
        self._pose = torch.cat([final_xy, new_yaw.unsqueeze(-1)], dim=-1)
        self._write_robot_pose(self._all_ids, self._pose)

    def _apply_action(self) -> None:
        if not self._physics:
            self._robot.set_joint_velocity_target_index(target=torch.zeros_like(self._wheel_cmd), joint_ids=self._wheel_ids)
            return
        cfg = self.cfg
        s = self._robot_state()
        x0, y0, yaw0 = self._cmd_start[:, 0], self._cmd_start[:, 1], self._cmd_start[:, 2]
        rotating = self._cmd_phase == 0
        moving = self._cmd_phase == 1

        # unwrapped yaw: with the error model a rotation command can exceed +-180 deg
        self._cmd_turned = self._cmd_turned + wrap_to_pi(s["yaw"] - self._cmd_prev_yaw)
        self._cmd_prev_yaw = s["yaw"].clone()
        rem_a = self._cmd_rot - self._cmd_turned
        w = torch.sign(rem_a) * torch.sqrt(2.0 * cfg.ctrl_alpha_dec * rem_a.abs()).clamp(cfg.ctrl_w_min, cfg.ctrl_w_max)
        rot_done = rotating & (rem_a.abs() <= cfg.ctrl_ang_tol_deg * _DEG)
        prog = (s["xy"][:, 0] - x0) * torch.cos(yaw0) + (s["xy"][:, 1] - y0) * torch.sin(yaw0)
        rem_d = self._cmd_dist - prog
        v = torch.sqrt(2.0 * cfg.ctrl_a_dec * rem_d.clamp(min=0.0)).clamp(cfg.ctrl_v_min, cfg.ctrl_v_max)
        move_done = moving & (rem_d <= cfg.ctrl_dist_tol)

        v_cmd = torch.where(moving & ~move_done, v, torch.zeros_like(v))
        w_cmd = torch.where(moving, self._cmd_curv * v_cmd, torch.where(rotating & ~rot_done, w, torch.zeros_like(w)))
        gain = torch.where(moving, torch.ones_like(w_cmd), torch.full_like(w_cmd, cfg.turn_gain))
        # the move starts once the wheels have stopped after the rotation
        next_phase = torch.where(self._cmd_dist > 0.0, 1, 2)
        settled = self._wheel_cmd.abs().max(dim=-1).values < 0.5
        start_move = rot_done & settled
        self._cmd_start = torch.where(start_move.unsqueeze(-1), torch.cat([s["xy"], s["yaw"].unsqueeze(-1)], dim=-1), self._cmd_start)
        self._cmd_phase = torch.where(start_move, next_phase, self._cmd_phase)
        self._cmd_phase = torch.where(move_done, 2, self._cmd_phase)
        self._cmd_active = self._cmd_phase < 2

        v_left = v_cmd - 0.5 * WHEEL_TRACK * gain * w_cmd
        v_right = v_cmd + 0.5 * WHEEL_TRACK * gain * w_cmd
        self._wheel_targets = torch.stack([v_left, v_right], dim=-1) / WHEEL_RADIUS * self._wheel_sign
        max_delta = cfg.wheel_accel_limit * self.physics_dt
        self._wheel_cmd = self._wheel_cmd + (self._wheel_targets - self._wheel_cmd).clamp(-max_delta, max_delta)
        self._robot.set_joint_velocity_target_index(target=self._wheel_cmd, joint_ids=self._wheel_ids)

    def _update_believed_pose(self, env_ids: torch.Tensor | None = None, reset: bool = False) -> None:
        cfg = self.cfg
        ids = self._all_ids if env_ids is None else env_ids
        m = ids.numel()
        std = torch.tensor([cfg.loc_walk_xy_std, cfg.loc_walk_xy_std, cfg.loc_walk_yaw_std_deg * _DEG], device=self.device)
        if reset:
            self._loc_err[ids] = 0.0
        else:
            self._loc_err[ids] = cfg.loc_walk_rho * self._loc_err[ids] + std * torch.randn(m, 3, device=self.device)
        b = self._pose[ids] + self._pose_bias[ids] + self._loc_err[ids]
        b[:, 2] = wrap_to_pi(b[:, 2])
        self._believed[ids] = b

    def _scan(self, env_ids: torch.Tensor, true_pose: torch.Tensor, believed: torch.Tensor, valid: torch.Tensor) -> None:
        cfg = self.cfg
        self._slam.integrate_scan(
            env_ids,
            true_pose,
            believed,
            self._obstacles(env_ids),
            valid,
            range_noise=cfg.slam_range_noise,
            p_miss=cfg.slam_p_miss,
            p_spurious=cfg.slam_p_spurious,
            p_clear_occupied=cfg.slam_p_clear_occupied,
        )

    def _get_observations(self) -> dict:
        cfg = self.cfg
        dev = self.device
        n = self.num_envs
        jitter = torch.randn(n, 3, device=dev) * torch.tensor(
            [cfg.obs_pose_xy_std, cfg.obs_pose_xy_std, cfg.obs_pose_yaw_std_deg * _DEG], device=dev
        )
        pose = self._believed + jitter
        pose[:, 2] = wrap_to_pi(pose[:, 2])
        self._obs_pose = pose
        heading = pose[:, 2] + cfg.obs_heading_std_deg * _DEG * torch.randn(n, device=dev)
        if self._physics:
            s = self._robot_state()
            vel = torch.stack([s["v_fwd"], s["w_z"]], dim=-1)
        else:
            vel = torch.zeros(n, 2, device=dev)
        vel = vel + torch.randn(n, 2, device=dev) * torch.tensor([cfg.obs_v_std, cfg.obs_w_std], device=dev)
        grid = self._slam.grid
        if cfg.scan_overlay:
            hits = self._slam.scan_hits(self._all_ids, self._pose, pose, self._obstacles(), num_rays=cfg.scan_overlay_rays,
                                        range_noise=cfg.slam_range_noise, p_miss=cfg.slam_p_miss)
            flat = torch.cat([grid.reshape(-1), torch.full((1,), C.CELL_UNKNOWN, dtype=grid.dtype, device=dev)])
            flat[hits.reshape(-1)] = C.CELL_OCCUPIED
            grid = flat[:-1].view_as(grid)
        obs = build_observation(self._vlidar, grid, pose, self._goal, vel, heading, self._last_act)
        return {"policy": obs}

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        cfg = self.cfg
        if self._physics:
            s = self._robot_state()
            self._pose = torch.cat([s["xy"], s["yaw"].unsqueeze(-1)], dim=-1)
            self._fell = s["up_z"] < 0.5
            self._path_collision[:] = False
            self._path_clear = self._box_distance(self._pose[:, :2])
        self._update_believed_pose()
        upd = torch.rand(self.num_envs, device=self.device) < cfg.map_update_prob
        self._scan(self._all_ids, self._pose, self._believed, upd)

        xy = self._pose[:, :2]
        self._dist = torch.linalg.norm(self._goal - xy, dim=-1)
        self._clear_obs = self._box_distance(xy)
        self._clear_bnd = boundary_distance(xy)
        self._ep_min_clear = torch.minimum(self._ep_min_clear, torch.minimum(self._clear_obs, self._path_clear))
        self._collision = self._path_collision | (self._clear_obs < cfg.collision_radius)
        self._out_of_bounds = (self._clear_bnd < cfg.boundary_radius) & ~self._collision
        failed = self._collision | self._out_of_bounds | self._fell
        self._success = (self._dist < cfg.goal_success_radius) & ~failed
        terminated = self._success | failed
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return terminated, time_out

    def _get_rewards(self) -> torch.Tensor:
        cfg = self.cfg
        progress = self._dist_prev - self._dist
        self._dist_prev = self._dist.clone()
        failed = self._collision | self._out_of_bounds | self._fell
        # include the swept path so a long move cannot graze an obstacle half-way
        clear = torch.minimum(self._clear_obs, self._path_clear)
        near_obs = ((cfg.d_safe - clear) / (cfg.d_safe - cfg.collision_radius)).clamp(0.0, 1.0) ** 2
        near_bnd = ((cfg.d_safe_boundary - self._clear_bnd) / (cfg.d_safe_boundary - cfg.boundary_radius)).clamp(0.0, 1.0) ** 2
        return (
            cfg.w_progress * progress
            + cfg.w_success * self._success.float()
            - cfg.w_failure * failed.float()
            - cfg.w_time * self._step_time
            - cfg.w_near * near_obs
            - cfg.w_near_boundary * near_bnd
        )

    def _outline_world(self, slots: torch.Tensor, centres: torch.Tensor, yaws: torch.Tensor) -> torch.Tensor:
        """(n, P_all, 2) arena-frame outline points of all slots; unused slots are moved to ``_FAR``."""
        k = self._outline_slot  # (P_all,)
        c, s = torch.cos(yaws[:, k]), torch.sin(yaws[:, k])  # (n, P_all)
        lx, ly = self._outline_local[:, 0], self._outline_local[:, 1]
        pts = centres[:, k] + torch.stack([c * lx - s * ly, s * lx + c * ly], dim=-1)
        return torch.where(slots[:, k].unsqueeze(-1), pts, torch.full_like(pts, _FAR))

    def _shape_distance(self, k: int, cand: torch.Tensor, yaw: torch.Tensor, pts: torch.Tensor) -> torch.Tensor:
        """(n, T, P) distance from pts (n, P, 2) to slot k placed at each candidate cand (n, T, 2)."""
        rel = pts.unsqueeze(1) - cand.unsqueeze(2)  # (n, T, P, 2)
        if k >= self._nb:  # cylinder
            return (torch.linalg.norm(rel, dim=-1) - self._slot_r[k]).clamp(min=0.0)
        h = self._box_h[0, k]
        c, s = torch.cos(yaw).view(-1, 1, 1), torch.sin(yaw).view(-1, 1, 1)
        qx = (c * rel[..., 0] + s * rel[..., 1]).abs() - h[0]
        qy = (-s * rel[..., 0] + c * rel[..., 1]).abs() - h[1]
        return torch.sqrt(qx.clamp(min=0) ** 2 + qy.clamp(min=0) ** 2)

    def _place_obstacles(self, n: int, start: torch.Tensor, goal: torch.Tensor, want: torch.Tensor,
                         fixed: torch.Tensor, fixed_c: torch.Tensor, fixed_yaw: torch.Tensor, cluster: torch.Tensor):
        """Batched rejection sampling of obstacle poses. ``fixed`` slots (scenarios) are taken as given.

        Returns centres (n, S, 2), yaws (n, S), placed (n, S) and the placement order (n, S), -1 = not placed.
        """
        cfg = self.cfg
        dev = self.device
        S = self._nb + self._nc
        tries = 32
        rows = torch.arange(n, device=dev)
        centres = torch.where(fixed.unsqueeze(-1), fixed_c, torch.zeros_like(fixed_c))
        yaws = torch.where(fixed, fixed_yaw, _uniform((n, S), math.pi, dev))
        placed = fixed.clone()
        order = torch.where(fixed, torch.zeros(n, S, dtype=torch.long, device=dev), torch.full((n, S), -1, dtype=torch.long, device=dev))
        b_lo = torch.tensor([-C.ARENA_SIZE_X / 2 + cfg.box_center_margin, -C.ARENA_SIZE_Y / 2 + cfg.box_center_margin], device=dev)
        b_hi = -b_lo
        for step, k in enumerate(torch.randperm(S).tolist()):
            if not bool(want[:, k].any()):
                continue
            # candidates: uniform, near the A-B segment, or next to a placed obstacle (cluster episodes)
            uni = b_lo + (b_hi - b_lo) * torch.rand(n, tries, 2, device=dev)
            t = torch.rand(n, tries, 1, device=dev) * 0.6 + 0.2
            path = start.unsqueeze(1) + t * (goal - start).unsqueeze(1) + 0.08 * torch.randn(n, tries, 2, device=dev)
            w = placed.float() + 1e-6
            j = torch.multinomial(w, tries, replacement=True)  # (n, T)
            ang = torch.rand(n, tries, device=dev) * 2 * math.pi
            rad = (self._slot_r[j] + self._slot_r[k]) * (0.4 + 0.6 * torch.rand(n, tries, device=dev))
            near = centres[rows.unsqueeze(-1), j] + rad.unsqueeze(-1) * torch.stack([torch.cos(ang), torch.sin(ang)], -1)
            u = torch.rand(n, tries, 1, device=dev)
            use_cluster = cluster.view(-1, 1, 1) & placed.any(dim=-1).view(-1, 1, 1) & (u < 0.6)
            cand = torch.where(use_cluster, near, torch.where(u < 0.8, path, uni))
            cand = torch.max(torch.min(cand, b_hi), b_lo)  # (n, T, 2)
            yaw_k = yaws[:, k]
            ok = torch.ones(n, tries, dtype=torch.bool, device=dev)
            for p in (start, goal):
                ok &= self._shape_distance(k, cand, yaw_k, p.unsqueeze(1)).squeeze(-1) >= cfg.spawn_box_clearance
            # gap checked both ways: their outlines vs this shape and this outline vs their shapes
            other = self._outline_world(placed, centres, yaws)  # (n, P_all, 2)
            gap = self._shape_distance(k, cand, yaw_k, other).min(dim=-1).values  # (n, T)
            c_, s_ = torch.cos(yaw_k).view(-1, 1, 1), torch.sin(yaw_k).view(-1, 1, 1)
            lo_ = self._outline[k]
            own = cand.unsqueeze(2) + torch.stack([c_ * lo_[:, 0] - s_ * lo_[:, 1], s_ * lo_[:, 0] + c_ * lo_[:, 1]], -1)
            obs_placed = Obstacles(
                centres[:, : self._nb], self._box_h[0].expand(n, -1, -1), yaws[:, : self._nb], placed[:, : self._nb],
                centres[:, self._nb :], self._cyl_r[0].expand(n, -1), placed[:, self._nb :],
            )
            gap = torch.minimum(gap, point_obstacle_distance(own.reshape(n, -1, 2), obs_placed).view(n, tries, -1).min(-1).values)
            ok &= (gap >= cfg.box_gap) | (cluster.unsqueeze(-1) & (gap <= cfg.cluster_gap))
            first = torch.argmax(ok.to(torch.uint8), dim=-1)
            take = ok.any(dim=-1) & want[:, k] & ~fixed[:, k]
            centres[:, k] = torch.where(take.unsqueeze(-1), cand[rows, first], centres[:, k])
            placed[:, k] |= take
            order[:, k] = torch.where(take, torch.full_like(order[:, k], step + 1), order[:, k])
        return centres, yaws, placed, order

    def _reachable(self, start: torch.Tensor, goal: torch.Tensor, obs: Obstacles, chunk: int = 512) -> torch.Tensor:
        """(n,) bool: flood fill from the start cell over cells where the robot fits."""
        n = start.shape[0]
        if n > chunk:
            return torch.cat([
                self._reachable(start[i : i + chunk], goal[i : i + chunk], Obstacles(*(t[i : i + chunk] for t in obs)))
                for i in range(0, n, chunk)
            ])
        cfg = self.cfg
        cells = self._cell_xy.unsqueeze(0).expand(n, -1, -1)
        free = (point_obstacle_distance(cells, obs) > cfg.collision_radius + 0.01) & (
            boundary_distance(cells) > cfg.boundary_radius
        )
        free = free.view(n, 1, C.GRID_H, C.GRID_W).float()

        def cell(p):
            j = torch.floor((p[:, 0] - C.GRID_ORIGIN_X) / C.GRID_RES).long().clamp(0, C.GRID_W - 1)
            i = torch.floor((p[:, 1] - C.GRID_ORIGIN_Y) / C.GRID_RES).long().clamp(0, C.GRID_H - 1)
            return i * C.GRID_W + j

        rows = torch.arange(n, device=self.device)
        reach = torch.zeros(n, C.GRID_H * C.GRID_W, device=self.device)
        reach[rows, cell(start)] = 1.0
        reach = reach.view(n, 1, C.GRID_H, C.GRID_W)
        # the blocked band around an obstacle is >= 5 cells wide, so a 5x5 step cannot jump over it
        for _ in range((C.GRID_H + C.GRID_W) * 2 // 2):
            reach = torch.nn.functional.max_pool2d(reach, 5, stride=1, padding=2) * free
        return reach.view(n, -1)[rows, cell(goal)] > 0.5

    def _reset_idx(self, env_ids: Sequence[int] | torch.Tensor | None):
        if env_ids is None:
            env_ids = torch.arange(self.num_envs, device=self.device)
        elif isinstance(env_ids, wp.array):
            env_ids = wp.to_torch(env_ids)
        env_ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        n = env_ids.numel()
        if n == 0:
            return

        valid = self._episode_valid[env_ids]
        extras: dict[str, float] = {}
        if bool(valid.any()):
            ended = env_ids[valid]
            succ = self._success[ended]
            timeout = self.reset_time_outs[ended] & ~(succ | self._collision[ended]
                                                     | self._out_of_bounds[ended] | self._fell[ended])
            extras["Metrics/success_rate"] = succ.float().mean().item()
            extras["Metrics/episode_steps"] = self.episode_length_buf[ended].float().mean().item()
            extras["Metrics/min_clearance"] = self._ep_min_clear[ended].clamp(max=1.0).mean().item()
            if bool(succ.any()):
                extras["Metrics/time_to_goal_s"] = self._ep_time[ended[succ]].mean().item()
            extras["Episode_Termination/success"] = int(succ.sum().item())
            extras["Episode_Termination/collision"] = int(self._collision[ended].sum().item())
            extras["Episode_Termination/out_of_bounds"] = int(self._out_of_bounds[ended].sum().item())
            extras["Episode_Termination/fell"] = int(self._fell[ended].sum().item())
            extras["Episode_Termination/time_out"] = int(timeout.sum().item())
            self._cur_successes += int(succ.sum().item())
            self._cur_episodes += int(ended.numel())
        self._maybe_promote_level()
        extras["Curriculum/level"] = float(self._level)
        self.extras["log"] = extras

        super()._reset_idx(env_ids)

        cfg = self.cfg
        dev = self.device
        nb, nc = self._nb, self._nc
        S = nb + nc
        max_obstacles, goal_max = cfg.curriculum_levels[self._level]
        origins = self.scene.env_origins[env_ids]
        rows = torch.arange(n, device=dev)

        probs = torch.tensor(cfg.scenario_probs, dtype=torch.float32, device=dev)
        scen = torch.multinomial(probs.expand(n, -1), 1).squeeze(-1)
        if max_obstacles == 0:
            scen.zero_()
        is_scen = scen != SCENARIO_RANDOM

        lo = torch.tensor([-C.ARENA_SIZE_X / 2 + cfg.spawn_margin, -C.ARENA_SIZE_Y / 2 + cfg.spawn_margin], device=dev)
        hi = -lo
        start = lo + (hi - lo) * torch.rand(n, 2, device=dev)
        yaw = _uniform(n, math.pi, dev)
        centre = (torch.rand(n, device=dev) < cfg.start_at_centre_prob) & ~is_scen
        start = torch.where(centre.unsqueeze(-1), 0.02 * torch.randn(n, 2, device=dev), start)
        yaw = torch.where(centre, 5.0 * _DEG * torch.randn(n, device=dev), yaw)
        tries = 32
        cand = lo + (hi - lo) * torch.rand(n, tries, 2, device=dev)
        d = torch.linalg.norm(cand - start.unsqueeze(1), dim=-1)
        ok = (d >= cfg.goal_min_dist) & (d <= goal_max)
        first = torch.argmax(ok.to(torch.uint8), dim=-1)
        goal = cand[rows, first]
        # fallback when no candidate fits
        ang = torch.rand(n, device=dev) * 2 * math.pi
        dist = cfg.goal_min_dist + (goal_max - cfg.goal_min_dist) * torch.rand(n, device=dev)
        fb = start + torch.stack([torch.cos(ang), torch.sin(ang)], dim=-1) * dist.unsqueeze(-1)
        goal = torch.where(ok.any(dim=-1, keepdim=True), goal, torch.max(torch.min(fb, hi), lo))

        # scenarios: midpoint mid, A-B direction u, obstacles across the segment along v
        mid = _uniform((n, 2), 0.25, dev)
        th = _uniform(n, math.pi, dev)
        u = torch.stack([torch.cos(th), torch.sin(th)], dim=-1)
        v = torch.stack([-torch.sin(th), torch.cos(th)], dim=-1)
        half = 0.5 * cfg.scenario_dist
        start = torch.where(is_scen.unsqueeze(-1), mid - half * u, start)
        goal = torch.where(is_scen.unsqueeze(-1), mid + half * u, goal)
        fixed = torch.zeros(n, S, dtype=torch.bool, device=dev)
        fixed_c = torch.zeros(n, S, 2, device=dev)
        fixed_yaw = th.unsqueeze(-1).expand(n, S).clone()  # thin side along A-B

        def put(mask, slot, offset):
            fixed[:, slot] |= mask
            fixed_c[:, slot] = torch.where(mask.unsqueeze(-1), mid + offset.unsqueeze(-1) * v, fixed_c[:, slot])

        zero = torch.zeros(n, device=dev)
        shift = _uniform(n, 0.08, dev)
        put(scen == SCENARIO_BOOK, BOOK_SLOTS[0], zero + shift)
        put(scen == SCENARIO_WALL, WALL_SLOTS[0], zero + shift)
        is_cl = scen == SCENARIO_CLUSTER
        put(is_cl, WALL_SLOTS[0], zero + 0.10)  # 0.6 m wall with a box at each end
        put(is_cl, 4, zero + 0.10 + 0.30 + 0.10)
        put(is_cl, 2, zero + 0.10 - 0.30 - 0.075)

        n_obs = torch.randint(0, max_obstacles + 1, (n,), device=dev)
        n_obs = torch.where(is_scen, n_obs.clamp(max=cfg.scenario_max_extra), n_obs)
        rank = torch.argsort(torch.argsort(torch.rand(n, S, device=dev), dim=-1), dim=-1)
        want = (rank < n_obs.unsqueeze(-1)) & ~fixed
        cluster = torch.rand(n, device=dev) < cfg.cluster_prob
        centres, yaws, placed, order = self._place_obstacles(n, start, goal, want, fixed, fixed_c, fixed_yaw, cluster)

        if cfg.reach_check and bool(placed.any()):
            box_h, cyl_r = self._box_h[env_ids], self._cyl_r[env_ids]
            check = rows[placed.any(dim=-1)]
            for _ in range(S + 1):
                if check.numel() == 0:
                    break
                obs = Obstacles(centres[check, :nb], box_h[check], yaws[check, :nb], placed[check, :nb],
                                centres[check, nb:], cyl_r[check], placed[check, nb:])
                check = check[~self._reachable(start[check], goal[check], obs)]
                if check.numel() == 0:
                    break
                pl = placed[check]
                last = torch.where(pl, order[check], torch.full_like(order[check], -1)).max(dim=-1).values
                placed[check] = pl & (order[check] != last.unsqueeze(-1))

        self._box_c[env_ids] = centres[:, :nb]
        self._box_yaw[env_ids] = yaws[:, :nb]
        self._box_active[env_ids] = placed[:, :nb]
        self._cyl_c[env_ids] = centres[:, nb:]
        self._cyl_active[env_ids] = placed[:, nb:]
        self._scenario[env_ids] = scen

        self._ep_move_scale[env_ids] = _uniform(n, cfg.move_scale_bias, dev)
        self._ep_curv[env_ids] = _uniform(n, cfg.move_curvature_bias, dev)
        self._ep_rot_scale[env_ids] = _uniform(n, cfg.rot_scale_bias, dev)
        self._ep_rot_off[env_ids] = _uniform(n, cfg.rot_offset_bias_deg, dev)
        bias = torch.stack(
            [
                _clipped_normal(n, cfg.pose_bias_xy_std, 2 * cfg.pose_bias_xy_std, dev),
                _clipped_normal(n, cfg.pose_bias_xy_std, 2 * cfg.pose_bias_xy_std, dev),
                _clipped_normal(n, cfg.pose_bias_yaw_std_deg, 2 * cfg.pose_bias_yaw_std_deg, dev) * _DEG,
            ],
            dim=-1,
        )
        self._pose_bias[env_ids] = bias

        start_pose = torch.cat([start, yaw.unsqueeze(-1)], dim=-1)
        self._pose[env_ids] = start_pose
        self._write_robot_pose(env_ids, start_pose)
        joint_pos = self._robot.data.default_joint_pos.torch[env_ids]
        joint_vel = self._robot.data.default_joint_vel.torch[env_ids]
        self._robot.write_joint_position_to_sim_index(position=joint_pos, env_ids=env_ids)
        self._robot.write_joint_velocity_to_sim_index(velocity=joint_vel, env_ids=env_ids)
        identity = torch.tensor([0.0, 0.0, 0.0, 1.0], device=dev).expand(n, 4)
        goal_pose = torch.cat([origins[:, :2] + goal, torch.full((n, 1), 0.002, device=dev), identity], dim=-1)
        self._goal_obj.write_root_pose_to_sim_index(root_pose=goal_pose, env_ids=env_ids)
        for k, obj in enumerate(self._boxes + self._cyls):
            on = placed[:, k]
            z = torch.where(on, torch.full((n,), OBSTACLE_HEIGHT / 2, device=dev), torch.full((n,), PARK_Z, device=dev))
            xy = origins[:, :2] + torch.where(on.unsqueeze(-1), centres[:, k], torch.zeros_like(centres[:, k]))
            pose = torch.cat([xy, z.unsqueeze(-1), _yaw_quat(yaws[:, k])], dim=-1)
            obj.write_root_pose_to_sim_index(root_pose=pose, env_ids=env_ids)

        # initial map: optional mapping pass from random viewpoints, then a scan at the start pose
        self._slam.clear(env_ids)
        uu = torch.rand(n, device=dev)
        p_empty, p_partial, _ = cfg.reveal_probs
        mode = torch.where(uu < p_empty, 0, torch.where(uu < p_empty + p_partial, 1, 2))
        n_views = torch.where(mode == 0, 0, torch.where(mode == 1, torch.randint(1, 3, (n,), device=dev), cfg.reveal_full_views))
        self._reveal_mode[env_ids] = mode
        map_bias = torch.stack(
            [
                _clipped_normal(n, cfg.map_bias_xy_std, 2 * cfg.map_bias_xy_std, dev),
                _clipped_normal(n, cfg.map_bias_xy_std, 2 * cfg.map_bias_xy_std, dev),
                _clipped_normal(n, cfg.map_bias_yaw_std_deg, 2 * cfg.map_bias_yaw_std_deg, dev) * _DEG,
            ],
            dim=-1,
        )
        nv = cfg.reveal_full_views
        if nv > 0:  # all viewpoints in one batch
            vp = torch.cat([lo + (hi - lo) * torch.rand(nv * n, 2, device=dev), _uniform((nv * n, 1), math.pi, dev)], dim=-1)
            ids_rep = env_ids.repeat(nv)
            clear = self._box_distance(vp[:, :2].view(nv, n, 2).transpose(0, 1), env_ids).transpose(0, 1).reshape(-1) > 0.12
            vb = vp + map_bias.repeat(nv, 1) + 0.005 * torch.randn(nv * n, 3, device=dev)
            view_k = torch.arange(nv, device=dev).repeat_interleave(n)
            self._scan(ids_rep, vp, vb, (n_views.repeat(nv) > view_k) & clear)
        self._update_believed_pose(env_ids, reset=True)
        self._scan(env_ids, start_pose, self._believed[env_ids], torch.ones(n, dtype=torch.bool, device=dev))

        self._goal[env_ids] = goal
        self._dist_prev[env_ids] = torch.linalg.norm(goal - start, dim=-1)
        self._dist[env_ids] = self._dist_prev[env_ids]
        self._last_act[env_ids] = 0.0
        self._path_clear[env_ids] = 1.0
        self._ep_min_clear[env_ids] = 10.0
        self._ep_time[env_ids] = 0.0
        self._path_collision[env_ids] = False
        self._cmd_active[env_ids] = False
        self._cmd_phase[env_ids] = 2
        self._wheel_targets[env_ids] = 0.0
        self._wheel_cmd[env_ids] = 0.0
        self._success[env_ids] = False
        self._collision[env_ids] = False
        self._out_of_bounds[env_ids] = False
        self._fell[env_ids] = False
        self._episode_valid[env_ids] = True

    def _maybe_promote_level(self) -> None:
        cfg = self.cfg
        if not cfg.curriculum_enabled or self._cur_episodes < cfg.curriculum_window_episodes:
            return
        rate = self._cur_successes / max(1, self._cur_episodes)
        if rate >= cfg.curriculum_promote_success and self._level < len(cfg.curriculum_levels) - 1:
            self._level += 1
            print(f"[benny_nav] curriculum: success {rate:.2f} -> level {self._level}", flush=True)
        self._cur_successes = 0
        self._cur_episodes = 0
