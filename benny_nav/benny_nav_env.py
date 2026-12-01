# SPDX-License-Identifier: MIT
"""Benny A->B navigation on a simulated SLAM occupancy grid with macro actions (Isaac Lab 3.0, direct workflow).

One RL step = one complete command, like on the real robot (``/robot_bridge/move`` or ``/robot_bridge/rotate``,
executed until done, robot at rest afterwards):

* ``0 MOVE`` forward ``cfg.move_step_m``; ``1 ROTATE_L`` ``+cfg.rotate_step_deg``; ``2 ROTATE_R`` ``-cfg.rotate_step_deg``.
* ``cfg.motion_model = "kinematic"`` (training): the new pose is the commanded motion plus the motion error model,
  collisions are checked along the swept path. ``"physics"``: a closed-loop wheel controller drives the PhysX robot until
  the (error-perturbed) commanded distance / angle is reached, then stops; ``decimation`` covers the slowest command.

After every decision a simulated 360 deg scan (true geometry, analytic ray casting) is written into a per-env
occupancy grid with the believed (SLAM) pose. The observation is built from that grid exactly like the deployment
module does (``benny_nav/obs_torch.py`` <-> ``benny_nav/deploy/obs_numpy.py``).

Frames: env frame == arena frame == map frame (centre of the 2.0 x 1.0 m arena at the env origin, +x along the long
side). The arena has no physical walls; leaving it (footprint crossing the boundary) is a failure.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import torch
import warp as wp

from isaaclab.envs import DirectRLEnv
from isaaclab.utils.math import quat_apply, quat_mul

from .assets import BASE_LINK_HEIGHT, BODY_TO_FORWARD_X_QUAT, WHEEL_RADIUS, WHEEL_TRACK
from .benny_nav_env_cfg import OBSTACLE_HEIGHT, OBSTACLE_SIZES, PARK_Z, BennyNavEnvCfg
from .deploy import contract as C
from .obs_torch import VirtualLidar, build_observation
from .sim_slam import SlamGridSim, boundary_distance, point_box_distance, wrap_to_pi

ACTION_MOVE, ACTION_ROTATE_L, ACTION_ROTATE_R = C.ACTION_MOVE, C.ACTION_ROTATE_L, C.ACTION_ROTATE_R
_DEG = math.pi / 180.0
_ROBOT_Z = BASE_LINK_HEIGHT + 0.004


def _yaw_quat(yaw: torch.Tensor) -> torch.Tensor:
    """Quaternion (x, y, z, w) of a rotation about world z."""
    half = 0.5 * yaw
    zeros = torch.zeros_like(yaw)
    return torch.stack([zeros, zeros, torch.sin(half), torch.cos(half)], dim=-1)


def _clipped_normal(shape, std: float, clip: float, device) -> torch.Tensor:
    return (std * torch.randn(shape, device=device)).clamp(-clip, clip)


def _uniform(shape, half: float, device) -> torch.Tensor:
    return (torch.rand(shape, device=device) * 2.0 - 1.0) * half


class BennyNavEnv(DirectRLEnv):
    cfg: BennyNavEnvCfg

    def __init__(self, cfg: BennyNavEnvCfg, render_mode: str | None = None, **kwargs):
        cfg.apply_motion_model()
        super().__init__(cfg, render_mode, **kwargs)
        self._physics = cfg.motion_model == "physics"

        self._robot = self.scene["robot"]
        self._goal_obj = self.scene["goal"]
        self._boxes = [self.scene[f"box_{i}"] for i in range(len(OBSTACLE_SIZES))]

        wheel_ids, _ = self._robot.find_joints(["left_wheel_joint", "right_wheel_joint"], preserve_order=True)
        self._wheel_ids = torch.tensor(wheel_ids, device=self.device)

        dev = self.device
        n = self.num_envs
        nb = len(OBSTACLE_SIZES)
        self._all_ids = torch.arange(n, device=dev)
        self._wheel_sign = torch.tensor([cfg.left_wheel_sign, cfg.right_wheel_sign], device=dev)
        self._forward_body = torch.tensor([[0.0, 0.0, 1.0]], device=dev)  # body +z is the "front" (see assets)
        self._up_body = torch.tensor([[0.0, 1.0, 0.0]], device=dev)  # body +y is "up"
        self._q_nominal = torch.tensor([BODY_TO_FORWARD_X_QUAT], device=dev)

        # obstacles (arena frame)
        self._box_h = (0.5 * torch.tensor(OBSTACLE_SIZES, device=dev)).unsqueeze(0).expand(n, nb, 2).contiguous()
        self._box_r = torch.linalg.norm(self._box_h[0], dim=-1)  # circumscribed radius per slot
        self._box_c = torch.zeros(n, nb, 2, device=dev)
        self._box_yaw = torch.zeros(n, nb, device=dev)
        self._box_active = torch.zeros(n, nb, dtype=torch.bool, device=dev)

        # task state (arena frame)
        self._pose = torch.zeros(n, 3, device=dev)  # TRUE pose (x, y, yaw)
        self._goal = torch.zeros(n, 2, device=dev)
        self._action = torch.full((n,), -1, dtype=torch.long, device=dev)  # last executed action (-1: none yet)
        self._dist = torch.zeros(n, device=dev)
        self._dist_prev = torch.zeros(n, device=dev)
        self._clearance = torch.ones(n, device=dev)
        self._path_collision = torch.zeros(n, dtype=torch.bool, device=dev)

        # motion error model: per-episode biases
        self._ep_move_scale = torch.zeros(n, device=dev)
        self._ep_curv = torch.zeros(n, device=dev)
        self._ep_rot_scale = torch.zeros(n, device=dev)
        self._ep_rot_off = torch.zeros(n, device=dev)

        # SLAM / localisation error
        self._pose_bias = torch.zeros(n, 3, device=dev)
        self._loc_err = torch.zeros(n, 3, device=dev)
        self._believed = torch.zeros(n, 3, device=dev)
        self._obs_pose = torch.zeros(n, 3, device=dev)
        self._slam = SlamGridSim(n, dev, num_rays=cfg.slam_num_rays, max_range=cfg.slam_max_range)
        self._vlidar = VirtualLidar(dev)

        # physics-mode controller state
        self._cmd_kind = torch.zeros(n, dtype=torch.long, device=dev)
        self._cmd_target = torch.zeros(n, device=dev)  # metres (MOVE) or signed radians (ROTATE)
        self._cmd_curv = torch.zeros(n, device=dev)  # [rad/m] drift curvature for MOVE
        self._cmd_start = torch.zeros(n, 3, device=dev)
        self._cmd_active = torch.zeros(n, dtype=torch.bool, device=dev)
        self._wheel_targets = torch.zeros(n, 2, device=dev)
        self._wheel_cmd = torch.zeros(n, 2, device=dev)

        # per-step flags (filled in _get_dones, consumed in _get_rewards / _reset_idx)
        self._success = torch.zeros(n, dtype=torch.bool, device=dev)
        self._collision = torch.zeros(n, dtype=torch.bool, device=dev)
        self._out_of_bounds = torch.zeros(n, dtype=torch.bool, device=dev)
        self._fell = torch.zeros(n, dtype=torch.bool, device=dev)
        self._episode_valid = torch.zeros(n, dtype=torch.bool, device=dev)  # False until the first reset happened
        self._reveal_mode = torch.zeros(n, dtype=torch.long, device=dev)  # 0 empty, 1 partial, 2 full start map

        # curriculum
        self._level = int(max(0, min(cfg.curriculum_start_level, len(cfg.curriculum_levels) - 1)))
        self._cur_successes = 0
        self._cur_episodes = 0

    # ------------------------------------------------------------------ helpers

    def _robot_state(self) -> dict[str, torch.Tensor]:
        """PhysX state of the robot: env-frame pose, upright-ness and body twist."""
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

    def _box_distance(self, xy: torch.Tensor, ids: torch.Tensor | None = None) -> torch.Tensor:
        if ids is None:
            return point_box_distance(xy, self._box_c, self._box_h, self._box_yaw, self._box_active)
        return point_box_distance(xy, self._box_c[ids], self._box_h[ids], self._box_yaw[ids], self._box_active[ids])

    # ------------------------------------------------------------------ actions

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        cfg = self.cfg
        dev = self.device
        n = self.num_envs
        act = actions.reshape(n, -1)[:, 0].round().long().clamp(0, C.NUM_ACTIONS - 1)
        self._action = act
        is_move = act == ACTION_MOVE
        sign = torch.where(act == ACTION_ROTATE_L, 1.0, -1.0)

        # ---- motion error model (sampled per command)
        d_cmd = cfg.move_step_m * (
            1.0 + _clipped_normal(n, cfg.move_scale_std, cfg.move_scale_clip, dev) + self._ep_move_scale
        )
        curv = self._ep_curv + cfg.move_yaw_std_deg * _DEG * torch.randn(n, device=dev) / max(cfg.move_step_m, 1e-3)
        rot_cmd = sign * cfg.rotate_step_deg * _DEG * (
            1.0 + _clipped_normal(n, cfg.rot_scale_std, cfg.rot_scale_clip, dev) + self._ep_rot_scale
        ) + (_clipped_normal(n, cfg.rot_offset_std_deg, cfg.rot_offset_clip_deg, dev) + self._ep_rot_off) * _DEG

        if self._physics:
            s = self._robot_state()
            self._cmd_start = torch.cat([s["xy"], s["yaw"].unsqueeze(-1)], dim=-1)
            self._cmd_kind = act
            self._cmd_target = torch.where(is_move, d_cmd, rot_cmd)
            self._cmd_curv = curv
            self._cmd_active[:] = True
            return

        # ---- kinematic execution
        x, y, yaw = self._pose[:, 0], self._pose[:, 1], self._pose[:, 2]
        dyaw_move = curv * d_cmd
        head_mid = yaw + 0.5 * dyaw_move
        lat = cfg.move_lateral_std * torch.randn(n, device=dev)
        mx = x + d_cmd * torch.cos(head_mid) - lat * torch.sin(yaw)
        my = y + d_cmd * torch.sin(head_mid) + lat * torch.cos(yaw)
        rx = x + cfg.rot_translation_std * torch.randn(n, device=dev)
        ry = y + cfg.rot_translation_std * torch.randn(n, device=dev)
        new_x = torch.where(is_move, mx, rx)
        new_y = torch.where(is_move, my, ry)
        new_yaw = wrap_to_pi(yaw + torch.where(is_move, dyaw_move, rot_cmd))

        # swept-path collision check (straight segment, 4 samples); stop at the first contact
        start = self._pose[:, :2]
        end = torch.stack([new_x, new_y], dim=-1)
        frac = torch.tensor([0.25, 0.5, 0.75, 1.0], device=dev)
        pts = start.unsqueeze(1) + frac.view(1, -1, 1) * (end - start).unsqueeze(1)  # (N, 4, 2)
        hit = self._box_distance(pts) < cfg.robot_radius  # (N, 4)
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
        is_move = self._cmd_kind == ACTION_MOVE

        # MOVE: progress along the initial heading, braking profile, drift curvature
        prog = (s["xy"][:, 0] - x0) * torch.cos(yaw0) + (s["xy"][:, 1] - y0) * torch.sin(yaw0)
        rem_d = self._cmd_target - prog
        v = torch.sqrt(2.0 * cfg.ctrl_a_dec * rem_d.clamp(min=0.0)).clamp(cfg.ctrl_v_min, cfg.ctrl_v_max)
        move_done = rem_d <= cfg.ctrl_dist_tol
        # ROTATE: closed loop on the yaw change since the command started
        turned = wrap_to_pi(s["yaw"] - yaw0)
        rem_a = self._cmd_target - turned
        w = torch.sign(rem_a) * torch.sqrt(2.0 * cfg.ctrl_alpha_dec * rem_a.abs()).clamp(cfg.ctrl_w_min, cfg.ctrl_w_max)
        rot_done = rem_a.abs() <= cfg.ctrl_ang_tol_deg * _DEG

        done = torch.where(is_move, move_done, rot_done)
        self._cmd_active &= ~done
        active = self._cmd_active
        v_cmd = torch.where(is_move & active, v, torch.zeros_like(v))
        w_cmd = torch.where(is_move, self._cmd_curv * v_cmd, torch.where(active, w, torch.zeros_like(w)))
        gain = torch.where(is_move, torch.ones_like(w_cmd), torch.full_like(w_cmd, cfg.turn_gain))
        v_left = v_cmd - 0.5 * WHEEL_TRACK * gain * w_cmd
        v_right = v_cmd + 0.5 * WHEEL_TRACK * gain * w_cmd
        self._wheel_targets = torch.stack([v_left, v_right], dim=-1) / WHEEL_RADIUS * self._wheel_sign
        # Rate-limit the wheel command so abrupt changes do not pitch the top-heavy robot over.
        max_delta = cfg.wheel_accel_limit * self.physics_dt
        self._wheel_cmd = self._wheel_cmd + (self._wheel_targets - self._wheel_cmd).clamp(-max_delta, max_delta)
        self._robot.set_joint_velocity_target_index(target=self._wheel_cmd, joint_ids=self._wheel_ids)

    # ------------------------------------------------------------------ SLAM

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
            self._box_c[env_ids],
            self._box_h[env_ids],
            self._box_yaw[env_ids],
            self._box_active[env_ids],
            valid,
            range_noise=cfg.slam_range_noise,
            p_miss=cfg.slam_p_miss,
            p_spurious=cfg.slam_p_spurious,
            p_clear_occupied=cfg.slam_p_clear_occupied,
        )

    # ------------------------------------------------------------------ observations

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
        obs = build_observation(self._vlidar, self._slam.grid, pose, self._goal, vel, heading, self._action)
        return {"policy": obs}

    # ------------------------------------------------------------------ rewards / dones

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        cfg = self.cfg
        if self._physics:
            s = self._robot_state()
            self._pose = torch.cat([s["xy"], s["yaw"].unsqueeze(-1)], dim=-1)
            self._fell = s["up_z"] < 0.5
            self._path_collision[:] = False
        # SLAM: new believed pose and (usually) a new scan in the map
        self._update_believed_pose()
        upd = torch.rand(self.num_envs, device=self.device) < cfg.map_update_prob
        self._scan(self._all_ids, self._pose, self._believed, upd)

        xy = self._pose[:, :2]
        self._dist = torch.linalg.norm(self._goal - xy, dim=-1)
        box_d = self._box_distance(xy)
        bnd = boundary_distance(xy)
        self._clearance = torch.minimum(box_d, bnd)
        self._collision = self._path_collision | (box_d < cfg.robot_radius)
        self._out_of_bounds = (bnd < cfg.robot_radius) & ~self._collision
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
        near = ((cfg.d_safe - self._clearance) / (cfg.d_safe - cfg.robot_radius)).clamp(0.0, 1.0) ** 2
        return (
            cfg.w_progress * progress
            + cfg.w_success * self._success.float()
            - cfg.w_failure * failed.float()
            - cfg.w_step
            - cfg.w_near * near
        )

    # ------------------------------------------------------------------ reset

    def _reset_idx(self, env_ids: Sequence[int] | torch.Tensor | None):
        if env_ids is None:
            env_ids = torch.arange(self.num_envs, device=self.device)
        elif isinstance(env_ids, wp.array):
            env_ids = wp.to_torch(env_ids)
        env_ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        n = env_ids.numel()
        if n == 0:
            return

        # ---- logging + curriculum bookkeeping for the episodes that just ended
        valid = self._episode_valid[env_ids]
        extras: dict[str, float] = {}
        if bool(valid.any()):
            ended = env_ids[valid]
            timeout = self.reset_time_outs[ended] & ~(self._success[ended] | self._collision[ended]
                                                     | self._out_of_bounds[ended] | self._fell[ended])
            extras["Metrics/success_rate"] = self._success[ended].float().mean().item()
            extras["Metrics/episode_steps"] = self.episode_length_buf[ended].float().mean().item()
            extras["Episode_Termination/success"] = int(self._success[ended].sum().item())
            extras["Episode_Termination/collision"] = int(self._collision[ended].sum().item())
            extras["Episode_Termination/out_of_bounds"] = int(self._out_of_bounds[ended].sum().item())
            extras["Episode_Termination/fell"] = int(self._fell[ended].sum().item())
            extras["Episode_Termination/time_out"] = int(timeout.sum().item())
            self._cur_successes += int(self._success[ended].sum().item())
            self._cur_episodes += int(ended.numel())
        self._maybe_promote_level()
        extras["Curriculum/level"] = float(self._level)
        self.extras["log"] = extras

        super()._reset_idx(env_ids)

        cfg = self.cfg
        dev = self.device
        nb = len(OBSTACLE_SIZES)
        max_obstacles, goal_max = cfg.curriculum_levels[self._level]
        origins = self.scene.env_origins[env_ids]

        # ---- start A (random, or the demo convention: arena centre facing +x), goal B
        lo = torch.tensor([-C.ARENA_SIZE_X / 2 + cfg.spawn_margin, -C.ARENA_SIZE_Y / 2 + cfg.spawn_margin], device=dev)
        hi = -lo

        def sample_xy(count: int) -> torch.Tensor:
            return lo + (hi - lo) * torch.rand(count, 2, device=dev)

        start = sample_xy(n)
        yaw = _uniform(n, math.pi, dev)
        centre = torch.rand(n, device=dev) < cfg.start_at_centre_prob
        start = torch.where(centre.unsqueeze(-1), 0.02 * torch.randn(n, 2, device=dev), start)
        yaw = torch.where(centre, 5.0 * _DEG * torch.randn(n, device=dev), yaw)
        tries = 32
        cand = lo + (hi - lo) * torch.rand(n, tries, 2, device=dev)
        d = torch.linalg.norm(cand - start.unsqueeze(1), dim=-1)
        ok = (d >= cfg.goal_min_dist) & (d <= goal_max)
        first = torch.argmax(ok.to(torch.uint8), dim=-1)
        goal = cand[torch.arange(n, device=dev), first]
        # fallback (no valid candidate): random direction at a valid distance, clamped to the arena
        ang = torch.rand(n, device=dev) * 2 * math.pi
        dist = cfg.goal_min_dist + (goal_max - cfg.goal_min_dist) * torch.rand(n, device=dev)
        fb = start + torch.stack([torch.cos(ang), torch.sin(ang)], dim=-1) * dist.unsqueeze(-1)
        goal = torch.where(ok.any(dim=-1, keepdim=True), goal, torch.max(torch.min(fb, hi), lo))

        # ---- obstacles: random subset of slots, half of them near the A-B segment, vectorised rejection sampling
        n_obs = torch.randint(0, max_obstacles + 1, (n,), device=dev)
        rank = torch.argsort(torch.argsort(torch.rand(n, nb, device=dev), dim=-1), dim=-1)
        want = rank < n_obs.unsqueeze(-1)
        box_c = torch.zeros(n, nb, 2, device=dev)
        box_yaw = _uniform((n, nb), math.pi, dev)
        box_ok = torch.zeros(n, nb, dtype=torch.bool, device=dev)
        b_lo = torch.tensor([-C.ARENA_SIZE_X / 2 + cfg.box_center_margin, -C.ARENA_SIZE_Y / 2 + cfg.box_center_margin], device=dev)
        b_hi = -b_lo
        rows = torch.arange(n, device=dev)
        for k in range(nb):
            uni = b_lo + (b_hi - b_lo) * torch.rand(n, tries, 2, device=dev)
            t = torch.rand(n, tries, 1, device=dev) * 0.6 + 0.2
            path = start.unsqueeze(1) + t * (goal - start).unsqueeze(1) + 0.08 * torch.randn(n, tries, 2, device=dev)
            on_path = (torch.rand(n, 1, 1, device=dev) < 0.5)
            cand = torch.max(torch.min(torch.where(on_path, path, uni), b_hi), b_lo)  # (n, T, 2)
            h_k = self._box_h[0, k].view(1, 1, 2)
            yaw_k = box_yaw[:, k].view(n, 1)
            ok = torch.ones(n, tries, dtype=torch.bool, device=dev)
            for p in (start, goal):
                rel = p.unsqueeze(1) - cand
                c_, s_ = torch.cos(yaw_k), torch.sin(yaw_k)
                qx = (c_ * rel[..., 0] + s_ * rel[..., 1]).abs() - h_k[..., 0]
                qy = (-s_ * rel[..., 0] + c_ * rel[..., 1]).abs() - h_k[..., 1]
                ok &= torch.sqrt(qx.clamp(min=0) ** 2 + qy.clamp(min=0) ** 2) >= cfg.spawn_box_clearance
            gaps = torch.linalg.norm(cand.unsqueeze(2) - box_c.unsqueeze(1), dim=-1) - self._box_r[k] - self._box_r.view(1, 1, -1)
            ok &= ((gaps >= cfg.box_gap) | ~box_ok.unsqueeze(1)).all(dim=-1)
            first = torch.argmax(ok.to(torch.uint8), dim=-1)
            take = ok.any(dim=-1) & want[:, k]
            box_c[:, k] = torch.where(take.unsqueeze(-1), cand[rows, first], box_c[:, k])
            box_ok[:, k] = take
        self._box_c[env_ids] = box_c
        self._box_yaw[env_ids] = box_yaw
        self._box_active[env_ids] = box_ok

        # ---- per-episode motion biases and SLAM offsets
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

        # ---- write poses to the simulator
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
        for k, box in enumerate(self._boxes):
            on = box_ok[:, k]
            z = torch.where(on, torch.full((n,), OBSTACLE_HEIGHT / 2, device=dev), torch.full((n,), PARK_Z, device=dev))
            xy = origins[:, :2] + torch.where(on.unsqueeze(-1), box_c[:, k], torch.zeros_like(box_c[:, k]))
            pose = torch.cat([xy, z.unsqueeze(-1), _yaw_quat(box_yaw[:, k])], dim=-1)
            box.write_root_pose_to_sim_index(root_pose=pose, env_ids=env_ids)

        # ---- initial map: optional mapping pass from random viewpoints, then the first scan at the start pose
        self._slam.clear(env_ids)
        u = torch.rand(n, device=dev)
        p_empty, p_partial, _ = cfg.reveal_probs
        mode = torch.where(u < p_empty, 0, torch.where(u < p_empty + p_partial, 1, 2))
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
        if nv > 0:  # all mapping-pass viewpoints in one batched call (same env id repeated nv times)
            vp = torch.cat([lo + (hi - lo) * torch.rand(nv * n, 2, device=dev), _uniform((nv * n, 1), math.pi, dev)], dim=-1)
            ids_rep = env_ids.repeat(nv)
            clear = self._box_distance(vp[:, :2].view(nv, n, 2).transpose(0, 1), env_ids).transpose(0, 1).reshape(-1) > 0.12
            vb = vp + map_bias.repeat(nv, 1) + 0.005 * torch.randn(nv * n, 3, device=dev)
            view_k = torch.arange(nv, device=dev).repeat_interleave(n)
            self._scan(ids_rep, vp, vb, (n_views.repeat(nv) > view_k) & clear)
        self._update_believed_pose(env_ids, reset=True)
        self._scan(env_ids, start_pose, self._believed[env_ids], torch.ones(n, dtype=torch.bool, device=dev))

        # ---- bookkeeping
        self._goal[env_ids] = goal
        self._dist_prev[env_ids] = torch.linalg.norm(goal - start, dim=-1)
        self._dist[env_ids] = self._dist_prev[env_ids]
        self._action[env_ids] = -1
        self._path_collision[env_ids] = False
        self._cmd_active[env_ids] = False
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
