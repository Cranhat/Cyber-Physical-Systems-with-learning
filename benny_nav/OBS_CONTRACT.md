# Benny sim-to-real contract (`Isaac-Benny-Nav-v1`, policy v3): map-based continuous macro actions

This document defines what the policy sees and does, both in the Isaac Lab training env (`benny_nav/`) and on the
real robot (ROS 2 stack + the deployment module `benny_nav/deploy/`). The constants live in
**`benny_nav/deploy/contract.py`**, which both sides import. The observation is computed by two twin implementations,
`benny_nav/obs_torch.py` (sim, batched) and `benny_nav/deploy/obs_numpy.py` (robot). They are proven identical by
`benny_nav/deploy/tests/test_obs_equivalence.py`.

> History: `v0` (72 raw LD06 beams, velocity primitives) is in the git history (commit `3008014`). `v1`
> (2026-12-01: 2 × 1 m arena, 3 actions MOVE 0.15 / ROTATE ±20°, 82-dim observation, no inflation) is replaced by
> `v2` (2026-12-06, 6 discrete actions MOVE 0.15 / 0.30 m, ROTATE ±20 / ±60°, 97-dim observation with the last 3
> actions) after the first real-robot tests: the robot was slow, could not get around a thin book and drove too close
> to obstacles. `v3` (2026-12-06): continuous rotate-then-move decisions, a recurrent (GRU) policy, the latest scan
> drawn into the map (new obstacles seen at once), no waiting for the map.

---

## 1. Real system the contract is built for

| Topic | Type | Use |
|-------|------|-----|
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox map (every 0.5 s, 0.05 m cells, -1 unknown / 0 free / 100 occupied), origin = where SLAM started |
| `/scan` | `sensor_msgs/LaserScan` | latest LD06 scan, placed in the map with TF `map → laser` (scan overlay) |
| `/robot_bridge/pose` | `PoseStamped` | robot pose in the map frame (yaw CCW) |
| `/robot_bridge/velocity` | `TwistStamped` | `linear.x` m/s, `angular.z` rad/s CCW |
| `/goal_pose` | `PoseStamped` | goal B in the map frame |
| `/robot_bridge/rotate` | `Float32` | rotation [deg], CCW positive |
| `/robot_bridge/move` | `Float32` | forward distance [m] |
| `/robot_bridge/result` | `DiagnosticStatus` | level 0 = command done, 2 = failed |

The robot executes ONE command, stops, reports `result`, and only then gets the next command. A decision = a
rotation followed by a move; the node (`computer/nav/benny_nav_node.py`) sends the move right after the rotation's
result, and decides again once it has a pose and a scan newer than the move's result (at most 0.5 s wait for the
scan). It never waits for the map.

## 2. Actions (continuous, 2-D Gaussian policy; the mean at deployment)

The policy outputs `(a_rot, a_move)`, clipped to [-1, 1] (`contract.action_to_command`):

* rotate in place by `a_rot × 180°` (CCW positive), not executed if smaller than 2°;
* then drive forward `(a_move + 1) / 2 × 0.5 m`, not executed if shorter than 3 cm.

If neither command is executed the decision is a no-op ("wait"). There is no reverse and no STOP: the deployment
module returns "done" once the robot is within `SUCCESS_RADIUS = 0.15 m` of the goal. The policy is recurrent (GRU):
the ONNX model has the inputs `obs [1, 81]`, `h_in [1, 1, 256]` and the outputs `actions [1, 2]`, `h_out`; the
deployment module keeps `h` between decisions and zeroes it for a new goal.

At deployment a **safety filter** shortens the move so that the robot centre never passes closer than 0.11 m to the
centre of an occupied cell (raw map + scan overlay) ahead of it and ends at least 0.115 m inside the arena border
(re-checked from the pose reached after the rotation); after 12 decisions in a row without a move navigation stops
as "stuck" (the filter does not exist in training).

## 3. Frames and the virtual arena

* Arena 2.0 × 2.0 m, **no physical walls**: the boundary exists only in the map. Arena frame = centre of the arena,
  +x = robot heading at SLAM start, yaw CCW.
* Real robot convention: at SLAM start the robot stands at the arena centre, so the arena in the map frame is
  `x ∈ [-1, 1]`, `y ∈ [-1, 1]`. Other placements: `ARENA_CENTER_X/Y`, `ARENA_YAW_DEG` in `deploy/config.py`.
* Simulation: env frame == arena frame == map frame (arena centred at the env origin).
* **Canonical grid**: 44 × 44 cells of 0.05 m in the arena frame, covering the arena plus a 0.10 m margin
  (cell (0, 0) lower-left corner at (-1.1, -1.1); row = y, column = x, like `OccupancyGrid.data`). The deploy
  module resamples the SLAM map into it (nearest neighbour; cells outside the SLAM map are -1).
* **Scan overlay**: every return of the latest scan between 0.10 m and 3.0 m marks its cell occupied (training: a
  360-ray scan cast from the true pose against the true obstacles each decision, placed with the reported pose).
* **Inflation**: every occupied cell (`>= 50`) whose centre lies inside the arena is dilated by `INFLATE_CELLS = 1`
  cell (3 × 3, 8-connected). This closes the corner-only gaps of thin objects seen at an angle (a 1-cell diagonal
  line lets 0.02 m ray-marching samples slip through) and adds ~5 cm of standoff.
* **Virtual wall**: then every canonical cell whose centre lies outside the arena rectangle is set to 100.

## 4. Observation (`OBS_DIM = 81`, float32)

```
obs = [ rays (72) | goal (3) | heading (2) | velocity (2) | previous action (2) ]
        0..71       72..74     75..76        77..78         79..80
```

| Slice | Content |
|-------|---------|
| `0:72` | **Virtual LiDAR** on the map + scan overlay, inflated and masked, from the policy-visible pose. Ray `k` points at `yaw + 5k°` **counter-clockwise** (0 = forward, 18 = left, 36 = back, 54 = right). Ray marching: samples at `0.02 m × (1..150)`; the range is the distance of the first sample in a cell with value `>= 50` (or outside the grid), else `d_max = 3.0 m`. **Unknown (-1) counts as free**. Normalised `range / 3.0`. |
| `72:75` | Goal: `(min(dist / 3.0, 2), sin ψ, cos ψ)`, `ψ = wrap(atan2(gy - y, gx - x) - yaw)` (CCW positive). |
| `75:77` | Heading in the arena frame: `(sin yaw, cos yaw)` (pose yaw). |
| `77:79` | Velocity `(clip(v / 0.2, ±2), clip(ω / 1.0, ±2))`: ≈ 0 at decision time, small noise in training. |
| `79:81` | Previous executed decision: `(rotation / 180°, move / 0.5 m)` after the dead zones (and the safety filter at deployment); zeros at the start of a goal. |

* `d_max = 3.0 m` (arena diagonal 2.83 m); the virtual wall always bounds the rays inside the arena.

## 5. Simulation of the SLAM map (training)

Per env, on the GPU (`benny_nav/sim_slam.py`):
* After every decision (with probability `map_update_prob = 0.7`; otherwise the map is stale), a 180-ray 360°
  scan (range 3.0 m) is cast analytically from the **true** pose against the **true** obstacles (oriented boxes and
  cylinders). Cells along each ray are marked free and the end point is marked occupied, both written with the
  **believed** (SLAM) pose. Only the faces the robot has seen are in the map; behind them is unknown (= free).
* Start map: empty (only the first scan) with p = 0.4, partially revealed (1–2 extra scans from random viewpoints)
  with p = 0.3, fully revealed (6 extra scans) with p = 0.3.
* Imperfections: range noise σ = 1 cm; 3 % missed and 0.07 % phantom returns; an occupied cell seen free is cleared
  only with p = 0.3 (thin objects flicker); per-episode pose offset (σ 2 cm / 1°) and an independent offset of the
  pre-revealed map; AR(1) localisation drift (ρ 0.9, 4 mm / 0.3° per step); pose jitter (5 mm / 0.5°), heading
  jitter 0.5°, velocity noise (0.01 m/s, 0.03 rad/s).

## 6. Macro-action execution and motion error model

* Training (`motion_model = "kinematic"`): each decision rotates, then moves the robot by the commanded motion plus
  the error model in one RL step, with a 13-sample swept-path collision check (≤ 4 cm apart).
* Validation (`motion_model = "physics"`): one RL step = 8.0 s of PhysX (decimation 960 at 120 Hz). A closed-loop
  controller first turns by the (error-perturbed) angle (on the unwrapped yaw change, so > 180° works), waits for the
  wheels to stop, then drives the distance.
  Measured with the error model off (`benny_env_check.py --check motion`): 0.15 / 0.30 / 0.50 m → 0.1495 / 0.2996 /
  0.4989 m; +20 / −60° → +19.7 / −59.6°; +90° then 0.30 m → +89.9° and 0.297 m; no tip-overs.
* Error model: per-command distance error N(0, 5 %) clipped ±10 % plus a per-episode bias U(±5 %); lateral drift
  N(0, 5 mm) and heading change N(0, 1°) per 0.15 m (scaled with √(d / 0.15)); per-episode curve U(±0.15 rad/m);
  rotation error N(0, 7.5 %) clipped ±15 % plus N(0, 1°) clipped ±2°; per-episode rotation bias U(±5 %) + U(±1°);
  3 mm centre drift during rotations.

## 7. Task, termination, reward

* Start/goal: uniform in the arena with a 0.15 m border margin, ≥ 0.22 m from obstacles, goal distance in
  [0.3, curriculum max]. 20 % of the random episodes start at the arena centre facing +x (demo convention).
* Obstacles (0.20 m tall): 8 boxes 0.10–0.25 m, 2 standing books (0.03 × 0.25, 0.04 × 0.20 m), 2 walls
  (0.04 × 0.60, 0.05 × 0.80 m), 2 cylinders (r 0.05, 0.08 m); a random subset with random poses. 80 % of the
  candidate positions are near the A–B segment, 20 % uniform (≈ 27 % of the obstacles end up within 0.25 m of A–B).
  Surface gaps between obstacles are ≥ 0.30 m (passable); in 30 % of the episodes an obstacle may instead touch /
  overlap another one (gap ≤ 0.08 m: L / T shapes, impassable groups; 60 % of the candidates are drawn next to an
  already placed obstacle), and such a piece may then be 0.08–0.30 m from a third obstacle (narrow passages).
  A flood fill on the grid drops the last placed obstacles until the goal is reachable.
* Fixed scenarios (15 % of the episodes, also selectable in `benny_eval.py --scenario`): start and goal 1.2 m apart,
  across the middle of A–B a standing book, a 0.6 m wall, or a cluster (0.6 m wall + two boxes, 0.95 m long),
  plus up to 2 random obstacles.
* Success: true distance to the goal < 0.15 m. Failure: robot centre closer than **0.12 m** to an obstacle anywhere
  on the swept path, centre closer than 0.10 m to the arena boundary, or tipping over (physics mode). Time-out: 150
  decisions.
* Reward per decision: `5 × progress[m] + 10 × success − 15 × failure − 0.03 × t[s] − 1.5 × near_obs² − 0.5 × near_bnd²`
  * `t` = estimated real wall-clock time of the decision: `0.3 + [rotate] (0.3 + 0.4 + |deg| / 60) + [move]
    (0.3 + 1.2 + m / 0.15)` s (a no-op costs 0.8 s); `scripts/measure_action_times.py` fits these on the robot.
  * `near_obs = clip((0.27 − d_obs) / (0.27 − 0.12), 0, 1)` with `d_obs` the minimum clearance along the whole move,
    `near_bnd = clip((0.18 − d_bnd) / (0.18 − 0.10), 0, 1)`.
* Curriculum (max obstacles, max goal distance): (0, 0.8 m) → (2, 1.4 m) → (4, 2.0 m) → (6, 2.4 m) → (8, 2.6 m),
  promoted at ≥ 80 % success over 2048 episodes.

## 8. Known gaps / checklist before the real run

1. The policy only knows the arena; it relies on the convention that the arena is centred at the SLAM origin
   (or on the configured placement).
2. Obstacles lower than the LiDAR plane (~0.10 m) are invisible to SLAM and therefore to the policy (a book lying
   flat). The safety filter only sees the map too.
3. Real execution errors larger than the trained model (±10 % distance, ±15 % / ±2° rotation) are outside the
   training distribution.
4. The time model is an estimate until measured on the robot; it only shapes the speed preference, not safety.
5. The robot is blind during one move (up to 0.5 m, ~4.5 s); the scan overlay only helps at the next decision.

## 9. Policy network and training

PPO (rsl_rl): actor GRU(256) → MLP [256, 128] → Gaussian (2), learned state-independent std (init 0.6); critic MLP
[512, 256, 128]; 32 decisions per env per update (also the truncated-BPTT length), lr 3e-4 adaptive (KL 0.01),
entropy 0.005, γ 0.99, λ 0.95; 2048 envs.
