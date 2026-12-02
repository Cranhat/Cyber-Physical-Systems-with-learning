# Benny sim-to-real contract (`Isaac-Benny-Nav-v1`): map-based macro actions

This document defines what the policy sees and does, both in the Isaac Lab training env (`benny_nav/`) and on the
real robot (ROS 2 stack written by the team + the deployment module `benny_nav/deploy/`). The constants live in
**`benny_nav/deploy/contract.py`**, which both sides import. The observation is computed by two twin implementations,
`benny_nav/obs_torch.py` (sim, batched) and `benny_nav/deploy/obs_numpy.py` (robot). They are proven identical by
`benny_nav/deploy/tests/test_obs_equivalence.py`.

> Legacy: the `v0` contract (72 raw LD06 beams binned CW at 10 Hz, 4 velocity primitives incl. STOP) is obsolete;
> it is kept only in the git history (commit `3008014`).

---

## 1. Real system the contract is built for

| Topic | Type | Use |
|-------|------|-----|
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox map (~1 Hz, 0.05 m cells, -1 unknown / 0 free / 100 occupied), origin = where SLAM started |
| `/robot_bridge/pose` | `PoseStamped` | robot pose in the map frame (yaw CCW) |
| `/robot_bridge/velocity` | `TwistStamped` | `linear.x` m/s, `angular.z` rad/s CCW |
| `/robot_bridge/heading` | `QuaternionStamped` | heading (CCW); used only if it is in the map frame |
| `/goal_pose` | `PoseStamped` | goal B in the map frame |
| `/robot_bridge/move` | `Float32` | forward distance [m] |
| `/robot_bridge/rotate` | `Float32` | rotation [deg by default], CCW positive |
| `/robot_bridge/result` | `DiagnosticStatus` | level 0 = command done, 2 = failed |

The robot executes ONE command, stops, reports `result`, and only then gets the next command. So the policy makes
one **decision per completed command** and the robot is at rest whenever a decision is made.

## 2. Actions (categorical, 3 classes; deterministic arg-max at deployment)

| id | name | command | trained step |
|----|------|---------|--------------|
| 0 | `MOVE` | `/robot_bridge/move` `+MOVE_STEP_M` | 0.15 m forward |
| 1 | `ROTATE_L` | `/robot_bridge/rotate` `+ROTATE_STEP` | +20° (CCW) |
| 2 | `ROTATE_R` | `/robot_bridge/rotate` `-ROTATE_STEP` | -20° (CW) |

There is no reverse and no STOP action: the deployment module returns `("done", None)` once the robot is within
`SUCCESS_RADIUS = 0.15 m` of the goal. The step sizes are config parameters (`move_step_m`, `rotate_step_deg` in the
env cfg; `MOVE_STEP_M`, `ROTATE_STEP`, `ROTATE_UNIT`, `ROTATE_SIGN` in `deploy/config.py`).

## 3. Frames and the virtual arena

* Arena 2.0 × 1.0 m, **no physical walls**: the boundary exists only in the map. Arena frame = centre of the arena,
  +x along the long side, yaw CCW.
* Real robot convention: at SLAM start the robot stands at the arena centre facing +x, so the arena in the map frame
  is `x ∈ [-1, 1]`, `y ∈ [-0.5, 0.5]`. Other placements: `ARENA_CENTER_X/Y`, `ARENA_YAW_DEG` in `deploy/config.py`.
* Simulation: env frame == arena frame == map frame (arena centred at the env origin).
* **Canonical grid**: 44 × 24 cells of 0.05 m in the arena frame, covering the arena plus a 0.10 m margin
  (cell (0, 0) lower-left corner at (-1.1, -0.6); row = y, column = x, like `OccupancyGrid.data`). The deploy
  module resamples the SLAM map into it (nearest neighbour; cells outside the SLAM map are -1).
* **Virtual wall**: before ray casting, every canonical cell whose centre lies outside the arena rectangle is set to
  100.

## 4. Observation (`OBS_DIM = 82`, float32)

```
obs = [ rays (72) | goal (3) | heading (2) | velocity (2) | prev_action (3) ]
        0..71       72..74     75..76        77..78         79..81
```

| Slice | Content |
|-------|---------|
| `0:72` | **Virtual LiDAR** on the masked canonical grid from the policy-visible pose. Ray `k` points at `yaw + 5k°` **counter-clockwise** (0 = forward, 18 = left, 36 = back, 54 = right). Ray marching: samples at `0.02 m × (1..125)`; the range is the distance of the first sample in a cell with value `>= 50` (or outside the grid), else `d_max = 2.5 m`. **Unknown (-1) counts as free** (optimistic). Normalised `range / 2.5` ∈ [0.008, 1]. |
| `72:75` | Goal: `(min(dist / 2.5, 2), sin ψ, cos ψ)`, `ψ = wrap(atan2(gy - y, gx - x) - yaw)` (CCW positive). |
| `75:77` | Heading in the arena frame: `(sin yaw_h, cos yaw_h)` (`yaw_h` = `/robot_bridge/heading` if in the map frame, else pose yaw). Meaningful because the virtual arena is aligned with the map axes. |
| `77:79` | Velocity `(clip(v / 0.2, ±2), clip(ω / 1.0, ±2))`: ≈ 0 at decision time (robot at rest), small noise in training. |
| `79:82` | One-hot of the previously executed action, all zeros for the first decision of a goal. |

Design choices:
* **CCW ray order** (math convention). The rays are cast on the map, so they no longer need to match the LD06's
  CW scan order.
* **Unknown = free, not randomised.** The real stack will always use this rule. Instead of randomising the rule,
  training randomises how much of the map is known at the start (empty / partial / full, §5), so the policy sees
  both optimistic unknown space and fully mapped arenas.
* `d_max = 2.5 m` (arena diagonal 2.24 m); the virtual wall always bounds the rays inside the arena.

## 5. Simulation of the SLAM map (training)

Per env, on the GPU (`benny_nav/sim_slam.py`):
* After every decision (with probability `map_update_prob = 0.8`; otherwise the map is stale, like a delayed or
  skipped slam_toolbox update), a 180-ray 360° scan is cast analytically from the **true** pose against the
  **true** boxes. Cells along each ray are marked free and the end point is marked occupied, both written with the
  **believed** (SLAM) pose.
* Start map: empty (only the first scan) with p = 0.4, partially revealed (1–2 extra scans from random viewpoints)
  with p = 0.3, fully revealed (6 extra scans, i.e. a mapping pass) with p = 0.3.
* Imperfections:
  * range noise σ = 1 cm;
  * 3 % missed returns and 0.07 % phantom returns per ray;
  * an occupied cell seen free is cleared only with p = 0.3 (log-odds inertia);
  * per-episode pose offset vs truth (σ 2 cm / 1°, clipped at 2σ) on the believed pose;
  * an independent offset of the same size for the pre-revealed part of the map;
  * AR(1) localisation drift (ρ 0.9, 4 mm / 0.3° per step);
  * pose jitter of what the policy sees (5 mm / 0.5°), heading jitter 0.5°, velocity noise (0.01 m/s, 0.03 rad/s).

## 6. Macro-action execution and motion error model

* Training (`motion_model = "kinematic"`): each decision moves the robot by the commanded motion plus the error
  model in one RL step (1 physics step), with a 4-sample swept-path collision check.
* Validation (`motion_model = "physics"`): one RL step = 1.4 s of PhysX (decimation 168 at 120 Hz). A per-physics-step
  closed-loop controller drives the wheels until the (error-perturbed) commanded distance (projected on the
  initial heading, braking profile 0.5 m/s²) or angle (yaw change, braking 4 rad/s², tolerance 0.5°) is reached,
  then stops. The wheel acceleration ramp (60 rad/s²) prevents tipping. `WHEEL_TRACK = 0.164 m`,
  `WHEEL_RADIUS = 0.016 m`, `turn_gain = 1.3` (the loop is closed on the yaw, so turn_gain only sets the turning speed).
  Measured with the error model off (`benny_env_check.py --check motion`): MOVE 0.1492 ± 0.0008 m for 0.15 m,
  ROTATE ±19.8 ± 0.5° for ±20°, lateral drift < 1 mm, all commands complete within the 1.4 s step, no tip-overs.
* Error model (both modes, all config parameters):
  * per-command MOVE distance error N(0, 5 %) clipped ±10 %, plus a per-episode bias U(±5 %);
  * lateral drift N(0, 5 mm);
  * heading change during a MOVE N(0, 1°) plus a per-episode systematic curve U(±0.15 rad/m);
  * per-command rotation error N(0, 7.5 %) clipped ±15 %, plus N(0, 1°) clipped ±2°;
  * per-episode rotation bias U(±5 %) + U(±1°);
  * 3 mm centre drift during in-place rotations.

## 7. Task, termination, reward

* Start/goal: uniform in the arena with a 0.15 m border margin, ≥ 0.18 m from boxes, goal distance in
  [0.3, curriculum max]. 20 % of the episodes start at the arena centre facing +x (demo convention).
* Obstacles: 0–4 kinematic boxes 0.20 m tall, chosen from 8 footprints between 0.10 × 0.10 and 0.25 × 0.25 m. Half
  of them are placed near the A–B segment. Their circumscribed circles keep ≥ 0.25 m apart, so the robot can always
  pass between two boxes.
* Success: true distance to the goal < 0.15 m. Failure: robot centre closer than the footprint radius 0.10 m to a
  box (or the swept path touches one), the centre closer than 0.10 m to the arena boundary (footprint leaves the
  arena), or tipping over (physics mode). Time-out: 150 decisions.
* Reward per decision: `5 × progress[m] + 10 × success − 10 × failure − 0.05 − 0.5 × clip((0.20 − clearance) / 0.10, 0, 1)²`.
  `clearance` is the true distance to the nearest box or to the boundary.
* Curriculum (max boxes, max goal distance): (0, 0.8 m) → (2, 1.2 m) → (3, 1.6 m) → (4, 2.2 m). The env is promoted
  at ≥ 80 % success over 2048 episodes.

## 8. Known gaps / checklist before the real run

1. slam_toolbox must refresh the map after small moves (`minimum_travel_distance` / `minimum_travel_heading`
   default to 0.5 m / 0.5 rad, larger than one step). See `deploy/DEPLOY.md`.
2. The policy only knows the arena; it relies on the convention that the arena is centred at the SLAM origin
   (or on the configured placement).
3. Obstacles lower than the LiDAR plane (~0.10 m) are invisible to SLAM and therefore to the policy.
4. Real execution errors larger than the trained model (±10 % distance, ±15 % / ±2° rotation) are outside the
   training distribution.
