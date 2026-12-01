# Benny Sim-to-Real Observation & Action Contract (`Isaac-Benny-Nav-v0`)

This document defines the **locked observation and action contract** between the
Isaac Lab 3.0 simulation environment (`benny_nav/`) and the physical **Benny**
differential-drive robot equipped with an **LDROBOT LD06** 2D 360° LiDAR,
wheel encoders, and 6-axis IMU (`robot/`, `computer/PROTOCOL`).

---

## 1. Observation Vector Layout (`dim = 81`, `float32`)

At every control step (`dt = 0.1 s`, 10 Hz, aligned with a full 10 Hz LD06 revolution),
the policy consumes a 1-D `float32` tensor of length **81**:

```
obs = [ lidar_norm (72) | goal (3) | prev_action (4) | twist (2) ]
        indices 0..71     72..74     75..78            79..80
```

| Slice | Dim | Name | Definition & Normalisation | Range / Units |
|-------|-----|------|----------------------------|---------------|
| `0:72` | **72** | `lidar_norm` | 360° scan binned into 72 sectors of **5°**; index `0` = robot forward (`0°`), index increases **clockwise (CW)** (`k · 5°` CW). On host, invalid/self-hit points `< d_min` (`0.05 m`) are ignored before sector min-pooling (empty sectors default to `d_max = 8.0 m`); in sim, rays are clamped to `[d_min, d_max] = [0.05, 8.0]` m. Values are divided by `d_max = 8.0` m and clipped to `[0, 1]`. | `[0.00625, 1.0]` (unitless) |
| `72:75` | **3** | `goal` | `(dist / goal_dist_scale, sin ψ, cos ψ)` where `dist` is Euclidean distance to goal B in the horizontal plane (`goal_dist_scale = 2.5` m) and `ψ = wrap_to_pi(atan2(y_B - y, x_B - x) - heading)` is the goal bearing in the robot right-handed frame (`+x` forward, `+y` left, `ψ > 0` = goal to the left / CCW). | `dist/2.5 ∈ [0, ∞)`, `sin ψ, cos ψ ∈ [-1, 1]` |
| `75:79` | **4** | `prev_action` | One-hot encoding of the discrete primitive command `a_{t-1}` executed during the preceding `0.1 s` control step (`[DRIVE, TURN_L, TURN_R, STOP]`). Initialised to `STOP = [0, 0, 0, 1]` on episode reset (`t = 0`). | `{0.0, 1.0}^4` |
| `79:81` | **2** | `twist` | `(v_fwd / v_const, ω_z / omega_const)` where `v_fwd` is forward linear velocity (`m/s`, positive = forward), `ω_z` is yaw angular velocity (`rad/s`, positive = CCW / left turn), `v_const = 0.18` m/s, `omega_const = 1.2` rad/s. | approx. `[-1.5, 1.5]` (unitless) |

### Locked Sensor & Simulation Parameters

| Field | Value | Notes |
|-------|-------|-------|
| Sensor | **LDROBOT LD06** | Datasheet range `0.02–12 m`, ~4500 pts/s, ~10 Hz scan (~450 pts/rev), CW left-handed sensor frame (`0°` = front) |
| FOV | `360°` | Full revolution |
| `N` beams | **72** | `5°` angular spacing |
| Angle `0` (`k = 0`) | Robot forward (`+x_robot`) | Matches LD06 `0°` front mark |
| Angle order | **CW** (clockwise) | Beam `k` (`k = 0..71`) is at `5k°` CW from forward (`-5k°` in right-handed yaw) |
| `d_min` | **0.05 m** | Returns `< 0.05 m` ignored on host (treated as invalid/self-hit → sector defaults to `d_max` unless another valid point hits that sector); in sim, robot mesh is excluded from `MultiMeshRayCaster` targets and noisy hits are clamped to `[0.05, 8.0]` m |
| `d_max` | **8.0 m** | Misses / empty sectors / far returns saturate to exact `8.0 m` (`1.0` after `/ d_max`; sim applies Gaussian noise only to hit rays `< d_max` so open sectors stay exact `1.0`) |
| Normalisation | `clamp(range, d_min, d_max) / d_max` | Clipped to `[0.0, 1.0]` |
| Pitch | `0°` | Flat 2D plane at `lidar_frame` (`~0.108 m` above ground: `base_link` at `0.021 m` + `0.087 m` offset, clear of floor & chassis) |
| Confidence | Not in obs | Used only on host for optional low-return filtering |
| Sim LiDAR noise | `σ = (0.0, 0.015, 0.03, 0.03)` m | Matches LD06 datasheet ranging accuracy (`±30 mm`) from mid curriculum (level ≥ 2); applied only to hit rays (`range < d_max`) |
| Sim Twist noise | `σ_v = (0.0, 0.005, 0.01, 0.01)` m/s, `σ_ω = (0.0, 0.02, 0.05, 0.05)` rad/s | Emulates wheel-odometry + IMU EKF velocity noise from mid curriculum |
| Sim Goal Pose noise | `σ_pos = (0.0, 0.01, 0.02, 0.02)` m, `σ_yaw = (0.0, 0.015, 0.03, 0.03)` rad | Emulates EKF position (`~2 cm`) and heading (`~1.7°`) estimation jitter from mid curriculum |
| RL control step `dt` | **0.1 s** (10 Hz) | `sim.dt = 1/120 s`, `decimation = 12` |

---

## 2. Action Space Contract (4 Exclusive Discrete Primitives)

The policy outputs 4 categorical logits; in evaluation/deployment the action is selected
deterministically via `argmax(logits) ∈ {0, 1, 2, 3}`.
Commanded linear velocity `v` and angular velocity `ω` are **strictly mutually exclusive** (never non-zero simultaneously):

| Action ID | Primitive | Commanded `v_fwd` (`m/s`) | Commanded `ω_z` (`rad/s`, +CCW) | Realised Sim Steady-State |
|-----------|-----------|---------------------------|---------------------------------|---------------------------|
| `0` | `DRIVE` | `+0.18` (`v_const`) | `0.0` | `v ≈ +0.165 m/s` (`~0.160 m/s` mean over 3 s incl. ramp), `ω ≈ 0` |
| `1` | `TURN_L` | `0.0` | `+1.2` (`+omega_const`) | `v ≈ 0`, `ω ≈ +1.23 rad/s` (CCW / left) |
| `2` | `TURN_R` | `0.0` | `-1.2` (`-omega_const`) | `v ≈ 0`, `ω ≈ -1.18 rad/s` (CW / right) |
| `3` | `STOP` | `0.0` | `0.0` | `v = 0`, `ω = 0` |

### Sim vs. Hardware Control Details

- **Sim-only wheel parameters (do NOT copy blindly to hardware)**:
  - In Isaac Lab (`benny_nav/assets/__init__.py` and `benny_nav/benny_nav_env_cfg.py`), `WHEEL_RADIUS = 0.016 m`, `WHEEL_TRACK = 0.1552 m`, `turn_gain = 1.3` (compensates PhysX caster scrubbing so realised yaw rate matches `1.2 rad/s`), `left_wheel_sign = +1.0`, `right_wheel_sign = -1.0` (mirrored right wheel USD joint axis), and `wheel_accel_limit = 60.0 rad/s²` (rate-limits wheel velocity targets across physics substeps to prevent pitching the top-heavy chassis; note that during the ~2–3 physics substeps of a `DRIVE ↔ TURN` ramp transition, transient `v_fwd` and `ω_z` can briefly co-occur).
- **Hardware mapping (`robot/main/Motor/MotorManager.hpp`, `robot/main/Motor/MotorManager.cpp`)**:
  - The ESP32 firmware runs its own closed-loop PID + 6-state EKF (`VelocityEkf`) with `wheelTrack = 0.145 m` and its own motor polarity. Do **not** apply `turn_gain = 1.3` or the USD `right_wheel_sign = -1.0` on the ESP32.
  - Note that the existing `moveWithVelocity(v, durationMs, ...)` and `rotateForAngle(angleDeg, speedMps, ...)` overloads in `MotorManager.cpp` are blocking loops that call `stop()` upon completion. For smooth `10 Hz` (`100 ms`) RL control without stopping every tick, call the **non-blocking** single-step `motorManager.moveWithVelocity(0.18f, imuAccel, imuGyroZ)` for `0 (DRIVE)`, a non-blocking differential wheel velocity target `v_wheel = ±0.5 * wheelTrack * 1.2 ≈ ±0.087 m/s` for `1 (TURN_L)` / `2 (TURN_R)` (verifying CCW vs CW polarity on the physical chassis), and `motorManager.stop()` for `3 (STOP)`. If using the blocking step-by-step API for initial bench tests, `0 (DRIVE)` corresponds to `0.018 m` at `0.18 m/s` and `1/2 (TURN_L/R)` to `±6.88 deg` at `speedMps ≈ 0.09 m/s`.

---

## 3. Host-Side Observation Recipe (LD06 Packets → 81-D Tensor)

### 3.1 LD06 Packet Decoding (`computer/PROTOCOL`, `computer/matlab_publisher.cpp`)

Each `LIDAR` packet (`TYPE = 0x54`, 47 bytes total, `dataLength = 0x2C`, `POINT_PER_PACK = 12`):
- `startAngle` (uint16 at byte offset 4) and `endAngle` (uint16 at byte offset 42) in `0.01°` units (`[0, 36000)`), increasing **clockwise (CW)** from the sensor front (`0°`).
- For point `i ∈ {0..11}` (byte offset `6 + 3*i`):
  - `distance_m = readU16(packet, 6 + 3*i) / 1000.0` (mm → m)
  - `confidence = packet[6 + 3*i + 2]`
  - `angle_cw_deg = (start_deg + (end_deg - start_deg) * i / 11.0) mod 360.0` (with `end_deg += 360.0` if `end_deg < start_deg`).

### 3.2 72-Sector CW Binning & Normalisation

Accumulate points over one full LD06 360° revolution (~450 points at 10 Hz, `dt ≈ 0.1 s`):

1. **Initialise** 72 sector bins to `d_max = 8.0`:
   `bins[0..71] = 8.0`
2. **Filter invalid / self-hit points**:
   Ignore any point with `distance_m < d_min` (`0.05 m` — covers LD06 `0` invalid distance and immediate sensor cover reflections) or within a static per-sector hardware chassis/mount mask `d_mask[k]` (calibrated once in open space for any standoffs/wires between `0.05 m` and `0.10 m`). Optionally ignore `confidence == 0`.
3. **Assign sector index `k ∈ {0..71}` (CW from forward, 5° per sector)**:
   - *Centered on sim ray angles `5k°` (recommended, zero angular phase shift vs sim RayCaster; verified to `< 0.004` normalised diff in `scripts/benny_env_check.py --check lidar`)*:
     `k = int(floor(((angle_cw_deg + 2.5) % 360.0) / 5.0))`
     *(Sector `0` covers `[-2.5°, +2.5°)` around `0°` forward; sector `k` is centered on `5k°` CW).*
4. **Sector minimum**:
   `bins[k] = min(bins[k], distance_m)`
5. **Clamp & normalise**:
   `lidar_norm[k] = clip(clamp(bins[k], 0.05, 8.0) / 8.0, 0.0, 1.0)`

### 3.3 Reference Python / PyTorch Implementation for Host Inference

```python
import math
import numpy as np
import torch

NUM_BEAMS = 72
D_MIN = 0.05
D_MAX = 8.0
GOAL_DIST_SCALE = 2.5
V_CONST = 0.18
OMEGA_CONST = 1.2


def bin_ld06_scan_cw(angles_cw_deg: np.ndarray, distances_m: np.ndarray) -> np.ndarray:
    """Convert one revolution (~450 pts) of LD06 (CW degrees, metres) into 72 normalised CW beams."""
    bins = np.full(NUM_BEAMS, D_MAX, dtype=np.float32)
    valid = np.isfinite(distances_m) & (distances_m >= D_MIN)
    if np.any(valid):
        ang = np.mod(angles_cw_deg[valid] + 2.5, 360.0)
        idx = (ang // 5.0).astype(np.int32) % NUM_BEAMS
        np.minimum.at(bins, idx, distances_m[valid].astype(np.float32))
    bins = np.clip(bins, D_MIN, D_MAX)
    return np.clip(bins / D_MAX, 0.0, 1.0)


def build_policy_obs(
    angles_cw_deg: np.ndarray,
    distances_m: np.ndarray,
    robot_xy: tuple[float, float],
    robot_yaw_rad: float,
    goal_xy: tuple[float, float],
    prev_action_id: int,
    v_fwd: float,
    omega_z: float,
    device: str = "cpu",
) -> torch.Tensor:
    """Build the (1, 81) float32 observation tensor matching Isaac-Benny-Nav-v0."""
    lidar_norm = bin_ld06_scan_cw(angles_cw_deg, distances_m)  # (72,)

    dx = goal_xy[0] - robot_xy[0]
    dy = goal_xy[1] - robot_xy[1]
    dist = math.hypot(dx, dy)
    # wrap_to_pi(atan2(dy, dx) - yaw) in right-handed world frame (+x forward at yaw=0, +y left, +yaw CCW)
    psi = math.remainder(math.atan2(dy, dx) - robot_yaw_rad, 2.0 * math.pi)
    goal = np.array([dist / GOAL_DIST_SCALE, math.sin(psi), math.cos(psi)], dtype=np.float32)

    prev_one_hot = np.zeros(4, dtype=np.float32)
    prev_one_hot[int(prev_action_id) % 4] = 1.0

    twist = np.array([v_fwd / V_CONST, omega_z / OMEGA_CONST], dtype=np.float32)

    obs = np.concatenate([lidar_norm, goal, prev_one_hot, twist], axis=0)
    assert obs.shape == (81,)
    return torch.from_numpy(obs).unsqueeze(0).to(device=device, dtype=torch.float32)
```

---

## 4. Known Sim-to-Real Domain Gaps & Hardware Calibration Checklist

1. **Goal relative pose (`goal[0:3]`) — GT + jitter in sim vs. EKF/Odometry on hardware**:
   - **In simulation**: Computed from ground-truth robot root pose `(x, y, heading)` perturbed by Gaussian position (`σ = 0.02 m`) and heading (`σ = 0.03 rad ≈ 1.7°`) noise at mid+ curriculum.
   - **On hardware**: Computed from the onboard 6-state EKF (`robot/main/EKF/VelocityEkf.hpp`: `(getX(), getY(), getYaw())`) or host-side SLAM relative to the commanded goal `(x_B, y_B)` initialized in the start frame `(0, 0, 0)`. Cumulative wheel-slip drift over long trajectories will shift the perceived goal unless corrected by SLAM.
2. **Body twist (`twist[0:2]`)**:
   - **In simulation**: Ground-truth `(v_fwd, ω_z)` corrupted by zero-mean Gaussian noise (`σ_v = 0.01 m/s`, `σ_ω = 0.05 rad/s` at mid+ curriculum). Note that steady-state `v_fwd / v_const` during `DRIVE` in sim is `~0.92` (`0.165 / 0.18`).
   - **On hardware**: Provided by EKF fused velocity `VelocityEkf::getVelocity()` for `v_fwd`, and bias-corrected IMU gyroscope `gyroZ - b_g` (`ACCEL` packet `0x67`) for `ω_z` (`+ω_z` = CCW / left turn).
3. **72-sector min-pooling vs. single-ray casting**:
   - Simulation casts 72 discrete rays at `5°` intervals (`0°, 5°, ..., 355°` CW). Host min-pools ~6.25 LD06 points per `5°` sector, which is slightly more conservative (by `~1.3 σ ≈ 0.04 m` on flat walls, and preserves thin obstacles within the `5°` wedge).
4. **Arena scale (`2.0 × 1.0 m` in sim vs. real room)**:
   - In simulation, walled episodes (`70%`) occur inside a `2.0 × 1.0 m` arena (`lidar_norm` wall hits in `0.014–0.28`), while wall-free episodes (`30%`) expose the policy to `1.0` (`d_max = 8.0 m`) open space with obstacles. On hardware, deploying in rooms larger than `2 × 1 m` will fall between these two regimes.
5. **Open Hardware Verification Items (before physical run)**:
   - **Stationary self-hit calibration**: Record 50 LD06 scans in open space; if any standoff/cable between `0.05 m` and `0.10 m` triggers a sector, set `d_mask[k]` for that sector.
   - **Beam height check**: Confirm physical LD06 optical plane height (`~10.8 cm` in USD) and ensure test obstacles exceed `15–20 cm` height.
   - **Turn polarity & TCP latency budget**: Verify `rotateForAngle` CCW/CW sign on hardware and ensure TCP scan-to-command round-trip stays within the `100 ms` (`10 Hz`) control period.
