#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Measure the real wall-clock time of rotations and moves on the robot (for the time model in the env cfg).

Run next to a running bridge + slam_toolbox (``./computer/scripts/ros.sh`` in another terminal), NOT together with
benny_nav. The robot drives forward and turns back, so give it ~0.8 m of free space in front::

    source ~/robot_bridge_ws/install/setup.bash
    python3 scripts/measure_action_times.py              # 3 repetitions (~72 commands, ~5 min)
    python3 scripts/measure_action_times.py --reps 1

For every command it measures the execution time (publish -> ``/robot_bridge/result``) and the delay until the next
``/scan`` stamped after the result (what benny_nav waits for before deciding). At the end it fits
``time = base + slope * size`` for rotations [deg] and moves [m] and prints the ``time_*`` values to paste into
``benny_nav/benny_nav_env_cfg.py`` (then re-train / fine-tune).
"""

from __future__ import annotations

import argparse
import statistics
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

ACTIONS = (("move", 0.05), ("move", 0.15), ("move", 0.30), ("move", 0.50),
           ("rotate", 10.0), ("rotate", 30.0), ("rotate", 60.0), ("rotate", 90.0), ("rotate", 180.0),
           ("rotate", -10.0), ("rotate", -30.0), ("rotate", -60.0), ("rotate", -90.0), ("rotate", -180.0))
INFERENCE_S = 0.05  # policy inference + node timer tick
SCAN_WAIT_LIMIT_S = 0.5  # benny_nav scan_wait_timeout


def sequence() -> list[int]:
    """One repetition, net displacement ~0: every move out and back (turning 180 deg in between), every rotation."""
    seq = []
    for m in (0, 1, 2, 3):
        seq += [m, 8, m, 13]  # out, +180, back, -180
    seq += [4, 9, 5, 10, 6, 11, 7, 12]
    return seq


class Meter(Node):
    def __init__(self, bridge: str):
        super().__init__("benny_measure_actions")
        self.pub = {"move": self.create_publisher(Float32, f"{bridge}/move", 10),
                    "rotate": self.create_publisher(Float32, f"{bridge}/rotate", 10)}
        self.result = None
        self.result_ros = None  # ROS time of the last result (to compare with /scan stamps, like benny_nav does)
        self.scan_time = None
        self.create_subscription(DiagnosticStatus, f"{bridge}/result", self._on_result,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

    def _on_result(self, msg: DiagnosticStatus) -> None:
        kind = {kv.key: kv.value for kv in msg.values}.get("type", "")
        if kind in ("move", "rotate"):
            self.scan_time = None  # a scan handled in the same spin right after this result must count
            self.result_ros = self.get_clock().now()
            self.result = (time.monotonic(), msg.level == DiagnosticStatus.OK, msg.message)

    def _on_scan(self, msg: LaserScan) -> None:
        # benny_nav waits for a scan STAMPED after the result, not just for the next message
        if self.result_ros is not None and Time.from_msg(msg.header.stamp) > self.result_ros and self.scan_time is None:
            self.scan_time = time.monotonic()

    def wait(self, cond, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if cond():
                return True
        return False

    def run(self, action: int) -> tuple[float, float]:
        kind, value = ACTIONS[action]
        self.result = None
        t0 = time.monotonic()
        self.pub[kind].publish(Float32(data=float(value)))
        if not self.wait(lambda: self.result is not None, 30.0):
            raise RuntimeError(f"no result for {kind} {value} within 30 s (bridge running? robot connected?)")
        t1, ok, message = self.result
        if not ok:
            raise RuntimeError(f"{kind} {value} failed: {message}")
        self.wait(lambda: self.scan_time is not None, SCAN_WAIT_LIMIT_S)
        scan_delay = (self.scan_time - t1) if self.scan_time is not None else SCAN_WAIT_LIMIT_S
        self.wait(lambda: False, 0.3)  # let the robot settle before the next command
        return t1 - t0, scan_delay


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--bridge", default="/robot_bridge")
    args = ap.parse_args()
    rclpy.init()
    node = Meter(args.bridge.rstrip("/"))
    execs: dict[int, list[float]] = {a: [] for a in range(len(ACTIONS))}
    scans: list[float] = []
    try:
        node.wait(lambda: False, 1.0)
        for rep in range(args.reps):
            for a in sequence():
                ex, sd = node.run(a)
                execs[a].append(ex)
                scans.append(sd)
                print(f"rep {rep + 1}: {ACTIONS[a][0]:6s} {ACTIONS[a][1]:+7.2f}  execution {ex:5.2f} s  "
                      f"next /scan after {sd:4.2f} s", flush=True)
    except (RuntimeError, KeyboardInterrupt) as e:
        print(f"stopped: {e}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print("\ncommand          n   execution [s]")
    fit = {"rotate": ([], []), "move": ([], [])}
    for a, (kind, value) in enumerate(ACTIONS):
        v = execs[a]
        if not v:
            continue
        sd = statistics.stdev(v) if len(v) > 1 else 0.0
        print(f"{kind:6s} {value:+7.2f}  {len(v):3d}   {statistics.mean(v):5.2f} +- {sd:4.2f}")
        fit[kind][0].extend([abs(value)] * len(v))
        fit[kind][1].extend(v)
    coef = {}
    for kind, (xs, ys) in fit.items():
        if len(set(xs)) >= 2:
            slope, base = statistics.linear_regression(xs, ys)
            coef[kind] = (base, slope)
    scan_wait = statistics.mean(scans) if scans else 0.1
    print(f"mean wait for a scan newer than the result: {scan_wait:.2f} s")
    if "rotate" in coef and "move" in coef:
        print("\nbenny_nav/benny_nav_env_cfg.py (execution times include the command overhead -> time_command 0):")
        print(f"    time_decision: float = {scan_wait + INFERENCE_S:.2f}")
        print("    time_command: float = 0.0")
        print(f"    time_rot_base: float = {coef['rotate'][0]:.2f}")
        print(f"    time_rot_per_deg: float = {coef['rotate'][1]:.4f}")
        print(f"    time_move_base: float = {coef['move'][0]:.2f}")
        print(f"    time_move_per_m: float = {coef['move'][1]:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
