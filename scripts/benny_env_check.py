#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Scripted checks of the Benny map-based macro-action environment (Isaac-Benny-Nav-v1).

    # macro-action accuracy in PhysX (closed-loop wheel controller), error model off, then on (vs. kinematic model)
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check motion --num_envs 64
    # simulated SLAM maps -> PNG (logs/benny_env_check/maps.png)
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check map --num_envs 16 --level 3
    # virtual LiDAR on the map vs. analytic ranges to the true geometry
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check lidar --num_envs 256 --level 3
    # random policy: terminations, finiteness, throughput
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check random --num_envs 2048 --steps 300
"""

import argparse
import contextlib
import math
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

import warp as wp  # noqa: E402

wp.config.enable_backward = False

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402

import benny_nav  # noqa: E402
from benny_nav.deploy import contract as C  # noqa: E402

from isaaclab.app import add_launcher_args, launch_simulation  # noqa: E402

from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--check", choices=["motion", "map", "lidar", "random"], default="random")
parser.add_argument("--level", type=int, default=4, help="curriculum level (obstacles / goal distance)")
parser.add_argument("--steps", type=int, default=200)
parser.add_argument("--motion_model", choices=["kinematic", "physics"], default=None)
parser.add_argument("--out", default="logs/benny_env_check")
add_launcher_args(parser)
argv = [a for a in sys.argv[1:] if a != "--headless"]
args_cli, hydra_args = setup_preset_cli(parser, argv)
sys.argv = [sys.argv[0]] + hydra_args

env_cfg, _ = resolve_task_config(benny_nav.TASK_ID, "")
env_cfg.scene.num_envs = args_cli.num_envs
env_cfg.curriculum_enabled = False
env_cfg.curriculum_start_level = args_cli.level
if args_cli.check == "motion":
    env_cfg.motion_model = "physics"
if args_cli.motion_model is not None:
    env_cfg.motion_model = args_cli.motion_model
args_cli.device = env_cfg.sim.device
out_dir = Path(args_cli.out)
out_dir.mkdir(parents=True, exist_ok=True)

ERROR_MODEL_KEYS = (
    "move_scale_std", "move_scale_bias", "move_lateral_std", "move_yaw_std_deg", "move_curvature_bias",
    "rot_scale_std", "rot_scale_bias", "rot_offset_std_deg", "rot_offset_bias_deg", "rot_translation_std",
)
SLAM_NOISE_KEYS = (
    "slam_range_noise", "slam_p_miss", "slam_p_spurious", "pose_bias_xy_std", "pose_bias_yaw_std_deg",
    "map_bias_xy_std", "map_bias_yaw_std_deg", "loc_walk_xy_std", "loc_walk_yaw_std_deg", "obs_pose_xy_std",
    "obs_pose_yaw_std_deg", "obs_heading_std_deg",
)


def act(u, value) -> torch.Tensor:
    if isinstance(value, torch.Tensor):
        return value.float().view(-1, 1).to(u.device)
    return torch.full((u.num_envs, 1), float(value), device=u.device)


def set_keys(cfg, keys, value=0.0, saved=None):
    saved = {} if saved is None else saved
    for k in keys:
        saved.setdefault(k, getattr(cfg, k))
        setattr(cfg, k, value)
    return saved


def clear_scene(u):
    """Centre all robots in an empty arena far from the goal (no terminations during the motion test)."""
    u._box_active[:] = False
    u._cyl_active[:] = False
    parked = torch.zeros(u.num_envs, 7, device=u.device)
    parked[:, :2] = u.scene.env_origins[:, :2]
    parked[:, 2] = -5.0
    parked[:, 6] = 1.0
    for box in u._boxes + u._cyls:
        box.write_root_pose_to_sim_index(root_pose=parked, env_ids=u._all_ids)
    u._goal[:] = 100.0
    pose = torch.zeros(u.num_envs, 3, device=u.device)
    pose[:, 2] = (torch.rand(u.num_envs, device=u.device) * 2 - 1) * math.pi
    u._pose[:] = pose
    u._write_robot_pose(u._all_ids, pose)
    u.episode_length_buf[:] = 0
    u._wheel_cmd[:] = 0.0


def true_pose(u):
    if u._physics:
        s = u._robot_state()
        return torch.cat([s["xy"], s["yaw"].unsqueeze(-1)], dim=-1)
    return u._pose.clone()


def motion_stats(u, n_cmds: int):
    """Execute n_cmds random commands from the arena centre; return realised vs. nominal errors per action."""
    res = {a: {"along": [], "lat": [], "dyaw": []} for a in range(len(PROBE_ACTIONS))}
    for _ in range(n_cmds):
        clear_scene(u)
        for _ in range(30):  # let the robot settle on its wheels after the teleport (physics only)
            if u._physics:
                u._robot.set_joint_velocity_target_index(target=torch.zeros_like(u._wheel_cmd), joint_ids=u._wheel_ids)
                u.scene.write_data_to_sim()
                u.sim.step(render=False)
                u.scene.update(dt=u.physics_dt)
        a = torch.randint(0, len(PROBE_ACTIONS), (u.num_envs,), device=u.device)
        p0 = true_pose(u)
        u.step(probe_actions(u, a))
        p1 = true_pose(u)
        d = p1[:, :2] - p0[:, :2]
        along = d[:, 0] * torch.cos(p0[:, 2]) + d[:, 1] * torch.sin(p0[:, 2])
        lat = -d[:, 0] * torch.sin(p0[:, 2]) + d[:, 1] * torch.cos(p0[:, 2])
        dyaw = torch.atan2(torch.sin(p1[:, 2] - p0[:, 2]), torch.cos(p1[:, 2] - p0[:, 2]))
        for k in range(len(PROBE_ACTIONS)):
            m = a == k
            res[k]["along"].append(along[m])
            res[k]["lat"].append(lat[m])
            res[k]["dyaw"].append(dyaw[m])
    return {k: {q: torch.cat(v[q]) for q in v} for k, v in res.items()}


# (rotation [deg], move [m]) probes for the motion check; a decision = rotate, then move
PROBE_ACTIONS = ((0.0, 0.15), (0.0, 0.30), (0.0, 0.50), (20.0, 0.0), (-60.0, 0.0), (180.0, 0.0), (90.0, 0.30))
PROBE_NAMES = tuple(f"rot{r:+.0f}/mv{m:.2f}" for r, m in PROBE_ACTIONS)


def probe_actions(u, idx):
    """Policy actions in [-1, 1] that produce PROBE_ACTIONS[idx]."""
    t = torch.tensor(PROBE_ACTIONS, device=u.device)[idx]
    return torch.stack([t[:, 0] / C.ROTATE_MAX_DEG, 2.0 * t[:, 1] / C.MOVE_MAX_M - 1.0], dim=-1)


def print_motion(label, stats, cfg):
    nominal = {k: (m, math.radians(r)) for k, (r, m) in enumerate(PROBE_ACTIONS)}
    for k, name in enumerate(PROBE_NAMES):
        s = stats[k]
        if s["along"].numel() == 0:
            continue
        d_nom, y_nom = nominal[k]
        print(
            f"[check] {label:22s} {name:12s} n={s['along'].numel():4d}  along {s['along'].mean():+.4f}+-{s['along'].std():.4f} m "
            f"(cmd {d_nom:.3f})  lateral {s['lat'].mean():+.4f}+-{s['lat'].std():.4f} m  "
            f"dyaw {math.degrees(s['dyaw'].mean()):+7.2f}+-{math.degrees(s['dyaw'].std()):.2f} deg (cmd {math.degrees(y_nom):+.1f})"
        )


with launch_simulation(env_cfg, args_cli), contextlib.ExitStack() as cleanup:
    env = gym.make(benny_nav.TASK_ID, cfg=env_cfg)
    cleanup.callback(env.close)
    obs, _ = env.reset()
    u = env.unwrapped
    print(f"[check] motion model {u.cfg.motion_model}, decimation {u.cfg.decimation}, step_dt {u.step_dt:.3f} s, "
          f"max episode length {u.max_episode_length} decisions, obs {tuple(obs['policy'].shape)}")
    cfg = u.cfg

    if args_cli.check == "motion":
        n_cmds = max(2, args_cli.steps // 50)
        saved = set_keys(cfg, ERROR_MODEL_KEYS, 0.0)
        u._ep_move_scale[:] = 0.0
        u._ep_curv[:] = 0.0
        u._ep_rot_scale[:] = 0.0
        u._ep_rot_off[:] = 0.0
        stats = motion_stats(u, n_cmds)
        print_motion("physics, no error", stats, cfg)
        # command completion inside one RL step
        print(f"[check] commands still active at the end of the RL step: {int(u._cmd_active.sum())}/{u.num_envs}")
        for k, (r, m) in enumerate(PROBE_ACTIONS):
            st = stats[k]
            if st["along"].numel() == 0:
                continue
            dyaw = torch.atan2(torch.sin(st["dyaw"] - math.radians(r)), torch.cos(st["dyaw"] - math.radians(r)))
            if r == 0.0:
                assert (st["along"] - m).abs().mean() < 0.01, f"{PROBE_NAMES[k]} distance off by > 1 cm"
            assert dyaw.abs().mean() < math.radians(2.0), f"{PROBE_NAMES[k]} angle off by > 2 deg"
        # error model on: physics vs. kinematic distribution (per-episode biases resampled at reset)
        for k, v in saved.items():
            setattr(cfg, k, v)
        env.reset()
        print_motion("physics, error model", motion_stats(u, n_cmds), cfg)
        u._physics = False
        env.reset()
        print_motion("kinematic, error model", motion_stats(u, n_cmds), cfg)
        print("[check] fell at the end of the test:", int(u._fell.sum()))

    elif args_cli.check == "map":
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.patches as mpatches
        import matplotlib.pyplot as plt

        n_show = min(8, u.num_envs)
        for _ in range(args_cli.steps if args_cli.steps < 50 else 6):
            obs, *_ = env.step(torch.rand(u.num_envs, C.ACTION_DIM, device=u.device) * 2 - 1)
        grids = u._slam.grid.cpu().numpy()
        rays = obs["policy"][:, C.OBS_RAYS].cpu().numpy() * C.RAY_D_MAX
        fig, axes = plt.subplots(math.ceil(n_show / 2), 2, figsize=(12, 3.2 * math.ceil(n_show / 2)))
        cmap = matplotlib.colors.ListedColormap(["#bbbbbb", "#ffffff", "#222222"])
        for e, ax in zip(range(n_show), axes.flat):
            g = grids[e]
            img = (g >= 0).astype(int) + (g >= C.OCC_THRESHOLD).astype(int)
            extent = (C.GRID_ORIGIN_X, C.GRID_ORIGIN_X + C.GRID_W * C.GRID_RES, C.GRID_ORIGIN_Y, C.GRID_ORIGIN_Y + C.GRID_H * C.GRID_RES)
            ax.imshow(img, origin="lower", extent=extent, cmap=cmap, vmin=0, vmax=2)
            ax.add_patch(mpatches.Rectangle((-C.ARENA_SIZE_X / 2, -C.ARENA_SIZE_Y / 2), C.ARENA_SIZE_X, C.ARENA_SIZE_Y,
                                            fill=False, ec="blue", lw=1.5))
            for b in range(u._cyl_c.shape[1]):
                if bool(u._cyl_active[e, b]):
                    ax.add_patch(mpatches.Circle(u._cyl_c[e, b].cpu().numpy(), float(u._cyl_r[e, b]), fill=False, ec="red"))
            for b in range(u._box_c.shape[1]):
                if not bool(u._box_active[e, b]):
                    continue
                c = u._box_c[e, b].cpu().numpy()
                h = u._box_h[e, b].cpu().numpy()
                yaw = float(u._box_yaw[e, b])
                corner = c - (math.cos(yaw) * h[0] - math.sin(yaw) * h[1], math.sin(yaw) * h[0] + math.cos(yaw) * h[1])
                ax.add_patch(mpatches.Rectangle(corner, 2 * h[0], 2 * h[1], angle=math.degrees(yaw), fill=False, ec="red", lw=1))
            p = u._pose[e].cpu().numpy()
            q = u._obs_pose[e].cpu().numpy()
            ax.add_patch(mpatches.Circle(p[:2], C.COLLISION_RADIUS, fill=False, ec="green"))
            for k in range(C.NUM_RAYS):
                a = q[2] + k * C.RAY_SPACING_RAD
                ax.plot([q[0], q[0] + rays[e, k] * math.cos(a)], [q[1], q[1] + rays[e, k] * math.sin(a)], c="orange", lw=0.4)
            ax.arrow(p[0], p[1], 0.12 * math.cos(p[2]), 0.12 * math.sin(p[2]), color="green", width=0.01)
            gx, gy = u._goal[e].cpu().numpy()
            ax.add_patch(mpatches.Circle((gx, gy), C.SUCCESS_RADIUS, fill=False, ec="magenta", ls="--"))
            mode = ["empty", "partial", "full"][int(u._reveal_mode[e])]
            scen = ["random", "book", "wall", "cluster"][int(u._scenario[e])]
            ax.set_title(f"env {e}: {scen}, start map {mode}, step {int(u.episode_length_buf[e])}", fontsize=9)
            ax.set_xlim(extent[0], extent[1])
            ax.set_ylim(extent[2], extent[3])
            ax.set_aspect("equal")
        fig.suptitle("SLAM grid (white free / grey unknown / black occupied), true obstacles red, virtual LiDAR "
                     "(inflated obstacles) orange")
        fig.tight_layout()
        path = out_dir / "maps.png"
        fig.savefig(path, dpi=110)
        known = (u._slam.grid >= 0).float().mean().item()
        print(f"[check] saved {path}; mean known fraction of the grid {known:.2f}")

    elif args_cli.check == "lidar":
        # Noise-free SLAM + fully revealed map: the virtual LiDAR must match analytic ranges to the true boxes and the
        # arena boundary (up to the grid discretisation), and ray k must point at +5k deg CCW.
        from benny_nav.obs_torch import VirtualLidar
        from benny_nav.sim_slam import ray_obstacle_distance

        set_keys(cfg, SLAM_NOISE_KEYS, 0.0)
        cfg.reveal_probs = (0.0, 0.0, 1.0)
        cfg.reveal_full_views = 12
        cfg.map_update_prob = 1.0
        obs, _ = env.reset()
        rot_only = torch.stack([torch.rand(u.num_envs, device=u.device) * 2 - 1, -torch.ones(u.num_envs, device=u.device)], -1)
        obs, *_ = env.step(rot_only)  # rotate in place (move = 0)
        pose = u._obs_pose
        vl0 = VirtualLidar(u.device)
        rng = vl0.ranges(vl0.mask(u._slam.grid), pose) * C.RAY_D_MAX  # without the inflation: map vs true geometry
        rng_infl = obs["policy"][:, C.OBS_RAYS] * C.RAY_D_MAX
        ang = pose[:, 2:3] + torch.arange(C.NUM_RAYS, device=u.device) * C.RAY_SPACING_RAD
        d_box = ray_obstacle_distance(pose[:, :2], ang, u._obstacles(), C.RAY_D_MAX)
        ca, sa = torch.cos(ang), torch.sin(ang)
        eps = 1e-9
        hx, hy = C.ARENA_SIZE_X / 2, C.ARENA_SIZE_Y / 2
        tx = torch.where(ca > 0, (hx - pose[:, 0:1]) / ca.clamp(min=eps), (-hx - pose[:, 0:1]) / ca.clamp(max=-eps))
        ty = torch.where(sa > 0, (hy - pose[:, 1:2]) / sa.clamp(min=eps), (-hy - pose[:, 1:2]) / sa.clamp(max=-eps))
        d_bnd = torch.minimum(tx, ty)
        expected = torch.minimum(d_box, d_bnd).clamp(max=C.RAY_D_MAX)
        alive = ~u.reset_buf
        err = (rng - expected)[alive]
        print(f"[check] virtual LiDAR vs analytic (true geometry), {int(alive.sum())} envs x {C.NUM_RAYS} rays:")
        print(f"[check]   mean error {err.mean():+.4f} m, mean |error| {err.abs().mean():.4f} m, "
              f"median |error| {err.abs().median():.4f} m, 95% |error| {err.abs().quantile(0.95):.4f} m")
        print(f"[check]   rays with |error| > 0.10 m: {100 * (err.abs() > 0.10).float().mean():.2f} % (map shadows / unseen box faces)")
        near_obs = (d_box < d_bnd)[alive]
        print(f"[check]   inflation: policy rays on obstacles are shorter by {(rng - rng_infl)[alive][near_obs].mean():.3f} m "
              f"on average (expected ~0.02-0.05)")
        # direction convention: empty 2 x 2 arena from (0.3, 0.1) facing +x
        g = torch.zeros(1, C.GRID_H, C.GRID_W, dtype=torch.int8, device=u.device)
        r0 = vl0.ranges(vl0.mask(g), torch.tensor([[0.3, 0.1, 0.0]], device=u.device))[0] * C.RAY_D_MAX
        e0, e18, e36, e54 = hx - 0.3, hy - 0.1, hx + 0.3, hy + 0.1
        print(f"[check]   empty arena from (0.3, 0.1) facing +x: ray0 {r0[0]:.3f} (exp {e0:.2f})  ray18/left {r0[18]:.3f} "
              f"(exp {e18:.2f})  ray36/back {r0[36]:.3f} (exp {e36:.2f})  ray54/right {r0[54]:.3f} (exp {e54:.2f})")
        assert abs(r0[18] - e18) < 0.03 and abs(r0[54] - e54) < 0.03, "ray order is not CCW"
        assert err.abs().median() < 0.04, "virtual LiDAR does not match the true geometry"

    else:
        totals: dict = {}
        total_reward = 0.0
        t0 = time.time()
        for step in range(args_cli.steps):
            actions = torch.rand(u.num_envs, C.ACTION_DIM, device=u.device) * 2 - 1
            obs, rew, term, trunc, extras = env.step(actions)
            total_reward += rew.mean().item()
            for key, val in (extras.get("log") or {}).items():
                if key.startswith("Episode_Termination/"):
                    totals[key] = totals.get(key, 0) + int(val)
            assert torch.isfinite(obs["policy"]).all(), "non-finite observation"
            assert torch.isfinite(rew).all(), "non-finite reward"
        torch.cuda.synchronize()
        dt = time.time() - t0
        print(f"[check] random policy {args_cli.steps} steps ok, mean step reward {total_reward / args_cli.steps:.4f}")
        print(f"[check] throughput {args_cli.steps * u.num_envs / dt:.0f} env-steps/s ({dt / args_cli.steps * 1000:.1f} ms/step)")
        print("[check] termination counts over run:", totals)
        print("[check] obs min/max:", obs["policy"].min().item(), obs["policy"].max().item())
    print("[check] done")
