# slam_project
A team project for university aimed at developing a modular SLAM (Simultaneous Localization and Mapping) system. The system enables real-time robot localization and environment mapping, supports sensors, and provides map and trajectory visualization.

# Cyber-Physical-Systems-with-learning

---

## Benny A->B navigation with obstacle avoidance (Isaac Sim 6.2 + Isaac Lab 3.0, map-based macro actions)

RL (`rsl_rl` PPO, custom categorical policy) for the **Benny** differential-drive robot: drive from A to B inside a
virtual `2.0 x 1.0 m` arena (boundary only in the map, no physical walls) with 0-4 random boxes. The policy works
exactly like the real ROS 2 stack:

* **Decisions on completed commands**: `0 MOVE` 0.15 m forward, `1 ROTATE_L` +20 deg, `2 ROTATE_R` -20 deg. The robot
  executes one command, stops, and only then is the next decision made (no reverse, no STOP; "done" within 0.15 m).
* **Input built only from what the ROS node has**: 72-ray *virtual LiDAR* ray-marched on the SLAM occupancy grid
  (`/map`, arena outside masked as occupied, unknown = free, CCW from forward, `d_max 2.5 m`) + goal
  `(dist / 2.5, sin, cos)` + heading `(sin, cos)` in the map frame + velocity + previous action (82 floats).
* **Simulated SLAM** per env on the GPU: progressive map reveal from simulated scans, empty / partial / full start map,
  pose offsets, localisation drift, missed/phantom returns, stale maps. **Motion error model**: +-10 % distance,
  +-15 % / +-2 deg rotation, lateral drift, per-episode systematic biases.

- **Package**: `benny_nav/` (task `Isaac-Benny-Nav-v1`), contract constants in `benny_nav/deploy/contract.py`
- **Contract**: `benny_nav/OBS_CONTRACT.md`
- **Deployment module (numpy + onnxruntime, no ROS/Isaac)**: `benny_nav/deploy/` - guide in Polish: `benny_nav/deploy/DEPLOY.md`
- **Scripts**: `scripts/benny_train.py`, `scripts/benny_play.py`, `scripts/benny_eval.py`, `scripts/benny_env_check.py`

### Run (fish, repo root)

Use a clean environment (no conda, no stale Isaac paths):

```fish
conda deactivate
set -e PYTHONPATH
set -e LD_LIBRARY_PATH
cd ~/PWR/7_sem/CPSwL
```

Isaac Lab 3.0 has no `--headless` flag: runs are headless by default, the GUI is enabled with `--viz kit`.

```fish
# environment checks: macro-action accuracy in PhysX | SLAM map PNG | virtual LiDAR vs truth | random policy
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check motion --num_envs 64
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check map --num_envs 16     # -> logs/benny_env_check/maps.png
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check lidar --num_envs 256
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_env_check.py --check random --num_envs 2048 --steps 300

# sim <-> deploy observation equivalence (torch vs numpy)
~/Omniverse/isaacsim-6.2/python.sh benny_nav/deploy/tests/test_obs_equivalence.py

# training (kinematic macro-action model, 2048 envs, ~1.6 s / iteration)
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_train.py --num_envs 2048 --max_iterations 1500

# evaluation at the hardest level (first episode of every env -> unbiased), exports policy.pt / policy.onnx
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --checkpoint latest --num_envs 1000 --episodes 1000
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --checkpoint latest --motion_model physics --num_envs 500 --episodes 500

# GUI demo (blue lines = virtual arena boundary)
~/Omniverse/isaacsim-6.2/python.sh scripts/benny_eval.py --viz kit --num_envs 4 --episodes 100000 --step_sleep 0.4
```

Logs and checkpoints go to `logs/rsl_rl/benny_nav/<timestamp>/` (TensorBoard: `tensorboard --logdir logs/rsl_rl`).

### Design

* `motion_model = "kinematic"` (training): one RL step = one command; new pose = command + error model, swept-path
  collision check; ~40k decisions/s with 2048 envs. `motion_model = "physics"` (validation): 1.4 s of PhysX per
  decision with a closed-loop wheel controller (distance along the initial heading / yaw change, braking profiles,
  60 rad/s^2 wheel ramp); `WHEEL_TRACK = 0.164 m`, `WHEEL_RADIUS = 0.016 m`.
* Reward: `5 x progress + 10 x success - 10 x failure - 0.05 per decision - 0.5 x soft clearance penalty`; failure =
  footprint (radius 0.10 m) touches a box or leaves the arena; episode limit 150 decisions; curriculum
  `(max boxes, max goal distance)`: `(0, 0.8) -> (2, 1.2) -> (3, 1.6) -> (4, 2.2)`.
* PPO: MLP `[256, 128, 64]`, 32 decisions per env per update, `lr 3e-4` adaptive, entropy `0.01`, `gamma 0.99`.

### Trained checkpoint & evaluation

- **Run**: `logs/rsl_rl/benny_nav/2026-12-01_20-31-41_v1_r1/` (2048 envs, 1500 iterations, ~40 min on 12 GB GPU);
  checkpoint `model_1499.pt`, exports `exported/policy.pt`, `exported/policy.onnx` (copied to
  `benny_nav/deploy/models/policy.onnx`), evaluation JSONs in `eval/`.
- **Training curve**: curriculum reached the hardest level after ~25 iterations; training success (stochastic policy)
  0.92 @ it 25, 0.98 @ 50, 0.99 @ 100, 0.995 @ 1499; ~11 decisions per episode.
- **Evaluation, hardest level (up to 4 boxes, goal up to 2.2 m, all noise on), deterministic policy, first episode
  of every env**:

| Setting | Episodes | Success | Collision | Out of arena | Time-out | Decisions to goal |
|---------|---------:|--------:|----------:|-------------:|---------:|------------------:|
| kinematic, mixed start map | 1000 | 99.8 % | 0.2 % | 0.0 % | 0.0 % | 11.1 |
| kinematic, empty start map | 1000 | 99.6 % | 0.4 % | 0.0 % | 0.0 % | 11.1 |
| kinematic, fully revealed start map | 1000 | 99.5 % | 0.4 % | 0.1 % | 0.0 % | 11.2 |
| PhysX closed-loop execution, mixed | 500 | 99.8 % | 0.0 % | 0.2 % | 0.0 % | 10.9 |
| stress: 2x motion errors, map updated 50 %, 2x pose offset | 1000 | 99.3 % | 0.3 % | 0.4 % | 0.0 % | 11.1 |
