#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Evaluate a trained Benny policy (Isaac-Benny-Nav-v1) and export policy.pt / policy.onnx (headless by default).

Statistics are unbiased: every env contributes exactly its FIRST episode (so use ``--num_envs`` >= ``--episodes``),
otherwise short episodes (fast successes / early collisions) would be over-represented.

    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --checkpoint latest --episodes 1000 --num_envs 1000
    # same policy, commands executed by the PhysX closed-loop wheel controller instead of the kinematic model
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --checkpoint latest --motion_model physics --num_envs 500 --episodes 500
    # fixed scenario: a standing book across the A-B segment (also: wall, cluster, random), no extra obstacles
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --checkpoint latest --scenario book --set scenario_max_extra=0
    # stress test: doubled motion errors, staler maps
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --checkpoint latest --set move_scale_std=0.1 map_update_prob=0.5
    # GUI (few envs, slowed down)
    ~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --viz kit --num_envs 4 --episodes 100000 --step_sleep 0.4

The policy acts deterministically (mean of the Gaussian). Reported per episode: outcome, decisions, minimum clearance to
obstacles (robot centre to obstacle surface, along the moves) and the estimated real time (decision time model).
"""

import argparse
import contextlib
import json
import os
import shutil
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

import warp as wp  # noqa: E402

wp.config.enable_backward = False

import torch  # noqa: E402

import benny_nav  # noqa: E402,F401  (registers the task)
from isaaclab.app import add_launcher_args, launch_simulation  # noqa: E402
from isaaclab_rl.entrypoints.backends import cli_args_rsl_rl as cli_args  # noqa: E402
from isaaclab_rl.entrypoints.backends.play_rsl_rl import _resolve_checkpoint  # noqa: E402
from isaaclab_rl.entrypoints.common import (  # noqa: E402
    apply_env_overrides,
    close_env,
    create_isaaclab_env,
    set_hydra_args,
)
from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlVecEnvWrapper,
    check_rsl_rl_version,
    create_rsl_rl_runner,
    handle_deprecated_rsl_rl_cfg,
)
from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli  # noqa: E402

from benny_nav.deploy import contract as C  # noqa: E402

# benny_nav_env.SCENARIO_NAMES (not imported here: the env module needs the simulation app; checked after start-up)
SCENARIO_NAMES = ("random", "book", "wall", "cluster")

KEYS = ("success", "collision", "out_of_bounds", "fell", "time_out")
MODES = ("empty", "partial", "full")


def _make_onnx_self_contained(path: str) -> None:
    """The torch exporter may store the weights in ``policy.onnx.data``; fold them into the single .onnx file."""
    import onnx

    model = onnx.load(path)  # also loads external data
    onnx.save_model(model, path, save_as_external_data=False)
    data = path + ".data"
    if os.path.exists(data):
        os.remove(data)


def main() -> int:
    parser = argparse.ArgumentParser(description="Evaluate a Benny navigation policy.")
    parser.add_argument("--task", default=benny_nav.TASK_ID)
    parser.add_argument("--agent", default="rsl_rl_cfg_entry_point")
    parser.add_argument("--num_envs", type=int, default=1000)
    parser.add_argument("--episodes", type=int, default=1000, help="Number of episodes (first episode of each env).")
    parser.add_argument("--level", type=int, default=None, help="Curriculum level to evaluate (default: hardest).")
    parser.add_argument("--motion_model", choices=["kinematic", "physics"], default=None)
    parser.add_argument("--reveal", choices=["mixed", "empty", "full"], default="mixed", help="Start-map mode.")
    parser.add_argument("--scenario", choices=["mixed", *SCENARIO_NAMES], default="mixed",
                        help="Obstacle layout: mixed = training mix, random, or a fixed book / wall / cluster across A-B.")
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--set", nargs="*", default=[], metavar="KEY=VALUE",
                        help="Override env cfg fields, e.g. --set map_update_prob=0.5 move_scale_std=0.1 (stress tests).")
    parser.add_argument("--step_sleep", type=float, default=0.0, help="Sleep per decision [s] (GUI viewing).")
    parser.add_argument("--json", default=None, help="Write the results to this JSON file.")
    parser.add_argument("--deploy_copy", action="store_true", help="Copy policy.onnx into benny_nav/deploy/models/.")
    parser.add_argument("--disable_fabric", action="store_true", default=False)
    cli_args.add_rsl_rl_args(parser)
    add_launcher_args(parser)
    argv = [a for a in sys.argv[1:] if a != "--headless"]
    args_cli, remaining = setup_preset_cli(parser, argv)
    set_hydra_args(remaining)
    args_cli.checkpoint = args_cli.checkpoint or "latest"
    args_cli.frontend = "torch"

    installed_version = check_rsl_rl_version()
    env_cfg, agent_cfg = resolve_task_config(args_cli.task, args_cli.agent, play_mode=True)
    with launch_simulation(env_cfg, args_cli), contextlib.ExitStack() as cleanup:
        agent_cfg = cli_args.update_rsl_rl_cfg(agent_cfg, args_cli)
        agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, installed_version)
        apply_env_overrides(args_cli, env_cfg)
        env_cfg.scene.num_envs = args_cli.num_envs
        if args_cli.level is not None:
            env_cfg.curriculum_start_level = args_cli.level
        if args_cli.motion_model is not None:
            env_cfg.motion_model = args_cli.motion_model
        if args_cli.reveal == "empty":
            env_cfg.reveal_probs = (1.0, 0.0, 0.0)
        elif args_cli.reveal == "full":
            env_cfg.reveal_probs = (0.0, 0.0, 1.0)
        if args_cli.scenario != "mixed":
            env_cfg.scenario_probs = tuple(float(nm == args_cli.scenario) for nm in SCENARIO_NAMES)
        for item in args_cli.set:
            key, val = item.split("=", 1)
            old = getattr(env_cfg, key)  # raises for unknown keys
            setattr(env_cfg, key, type(old)(val))
            print(f"[eval] override {key}: {old} -> {getattr(env_cfg, key)}")
        env_cfg.seed = args_cli.seed if args_cli.seed is not None else agent_cfg.seed

        log_root_path = os.path.abspath(os.path.join("logs", "rsl_rl", agent_cfg.experiment_name))
        resume_path = _resolve_checkpoint(args_cli, agent_cfg, env_cfg, log_root_path)
        if resume_path is None:
            return 1
        print(f"[eval] checkpoint: {resume_path}")

        env = create_isaaclab_env(args_cli.task, env_cfg, args_cli, convert_marl_to_single_agent=False)
        cleanup.callback(lambda: close_env(env))
        u = env.unwrapped
        assert tuple(sys.modules[type(u).__module__].SCENARIO_NAMES) == SCENARIO_NAMES
        env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
        runner = create_rsl_rl_runner(env, agent_cfg)
        runner.load(resume_path)
        policy = runner.get_inference_policy(device=u.device)
        export_dir = os.path.join(os.path.dirname(resume_path), "exported")
        runner.export_policy_to_jit(path=export_dir, filename="policy.pt")
        runner.export_policy_to_onnx(path=export_dir, filename="policy.onnx")
        _make_onnx_self_contained(os.path.join(export_dir, "policy.onnx"))
        print(f"[eval] exported policy.pt and policy.onnx to {export_dir}")
        if args_cli.deploy_copy:
            dst = REPO_ROOT / "benny_nav" / "deploy" / "models" / "policy.onnx"
            shutil.copy(os.path.join(export_dir, "policy.onnx"), dst)
            print(f"[eval] copied policy.onnx to {dst}")

        target = min(args_cli.episodes, u.num_envs)
        counted = torch.zeros(u.num_envs, dtype=torch.bool, device=u.device)
        stats = {m: {k: 0 for k in (*KEYS, "episodes")} for m in MODES}
        steps_success = {m: [] for m in MODES}
        min_clear: list[float] = []
        time_success: list[float] = []
        rot_abs: list[float] = []
        move_len: list[float] = []
        orig_reset = u._reset_idx

        def spy_reset(env_ids):
            ids = wp.to_torch(env_ids) if isinstance(env_ids, wp.array) else torch.as_tensor(env_ids, device=u.device)
            ids = ids.long()
            take = u._episode_valid[ids] & ~counted[ids]
            if bool(take.any()):
                ended = ids[take]
                counted[ended] = True
                flags = {
                    "success": u._success[ended],
                    "collision": u._collision[ended],
                    "out_of_bounds": u._out_of_bounds[ended],
                    "fell": u._fell[ended],
                }
                flags["time_out"] = ~(flags["success"] | flags["collision"] | flags["out_of_bounds"] | flags["fell"])
                mode = u._reveal_mode[ended]
                for mi, m in enumerate(MODES):
                    sel = mode == mi
                    stats[m]["episodes"] += int(sel.sum())
                    for k in KEYS:
                        stats[m][k] += int((flags[k] & sel).sum())
                    ok = sel & flags["success"]
                    steps_success[m].extend(u.episode_length_buf[ended[ok]].float().tolist())
                min_clear.extend(u._ep_min_clear[ended].clamp(max=2.0).tolist())
                time_success.extend(u._ep_time[ended[flags["success"]]].tolist())
            return orig_reset(env_ids)

        u._reset_idx = spy_reset

        print(f"[eval] level {u._level}, motion model {u.cfg.motion_model}, reveal {args_cli.reveal}, "
              f"{u.num_envs} envs, collecting {target} episodes ...")
        obs = env.get_observations()
        t0 = time.time()
        with torch.inference_mode():
            while int(counted.sum()) < target:
                actions = policy(obs)
                live = ~counted
                obs, _, dones, _ = env.step(actions)
                rot_abs.extend(u._last_act[live, 0].abs().tolist())
                move_len.extend(u._last_act[live, 1].tolist())
                policy.reset(dones)
                if args_cli.step_sleep > 0:
                    time.sleep(args_cli.step_sleep)

        total = {k: sum(stats[m][k] for m in MODES) for k in (*KEYS, "episodes")}
        all_steps = sum(steps_success.values(), [])
        print(f"[eval] ---------------- results ({time.time() - t0:.0f} s) ----------------")
        print(f"[eval] checkpoint {resume_path}")
        print(f"[eval] level {u._level}, motion model {u.cfg.motion_model}, episodes {total['episodes']}")

        def show(label, s, steps):
            n = max(1, s["episodes"])
            parts = "  ".join(f"{k} {100.0 * s[k] / n:5.1f}%" for k in KEYS)
            ms = f"{sum(steps) / len(steps):.1f}" if steps else "-"
            print(f"[eval] {label:8s} n={s['episodes']:5d}  {parts}  mean decisions to goal {ms}")

        show("all", total, all_steps)
        for m in MODES:
            if stats[m]["episodes"]:
                show(m, stats[m], steps_success[m])
        mc = torch.tensor(min_clear) if min_clear else torch.zeros(1)
        ts = torch.tensor(time_success) if time_success else torch.zeros(1)
        ra = torch.tensor(rot_abs) if rot_abs else torch.zeros(1)
        ml = torch.tensor(move_len) if move_len else torch.zeros(1)
        print(f"[eval] scenario {args_cli.scenario}: min obstacle clearance per episode (robot centre): median "
              f"{mc.median():.3f} m, 10% quantile {mc.quantile(0.1):.3f} m, below 0.15 m in "
              f"{100 * (mc < 0.15).float().mean():.1f} % of the episodes")
        print(f"[eval] estimated real time to the goal (decision time model): mean {ts.mean():.1f} s, "
              f"median {ts.median():.1f} s")
        print(f"[eval] decisions: |rotation| mean {ra.mean():.0f} deg (none in {100 * (ra == 0).float().mean():.0f} %), "
              f"move mean {ml.mean():.2f} m (none in {100 * (ml == 0).float().mean():.0f} %, >= 0.4 m in "
              f"{100 * (ml >= 0.4).float().mean():.0f} %)")
        if args_cli.json:
            out = {
                "checkpoint": resume_path,
                "level": u._level,
                "motion_model": u.cfg.motion_model,
                "reveal": args_cli.reveal,
                "all": total,
                "by_start_map": stats,
                "mean_decisions_to_goal": {m: (sum(v) / len(v) if v else None) for m, v in steps_success.items()},
                "mean_decisions_to_goal_all": sum(all_steps) / len(all_steps) if all_steps else None,
                "scenario": args_cli.scenario,
                "min_clearance_median": float(mc.median()),
                "min_clearance_q10": float(mc.quantile(0.1)),
                "min_clearance_below_0.15": float((mc < 0.15).float().mean()),
                "time_to_goal_mean_s": float(ts.mean()),
                "time_to_goal_median_s": float(ts.median()),
                "rotation_abs_mean_deg": float(ra.mean()),
                "move_mean_m": float(ml.mean()),
                "rotation_none_frac": float((ra == 0).float().mean()),
                "move_none_frac": float((ml == 0).float().mean()),
            }
            Path(args_cli.json).parent.mkdir(parents=True, exist_ok=True)
            Path(args_cli.json).write_text(json.dumps(out, indent=2))
            print(f"[eval] wrote {args_cli.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
