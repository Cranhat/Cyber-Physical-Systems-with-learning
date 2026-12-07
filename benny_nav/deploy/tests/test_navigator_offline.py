# SPDX-License-Identifier: MIT
"""Offline tests of the navigation loop (navigator.py) with a fake robot / bridge / SLAM / LiDAR."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from benny_nav.deploy import BennyDecider  # noqa: E402
from benny_nav.deploy.example_offline import synthetic_map  # noqa: E402
from benny_nav.deploy.navigator import DONE, EXECUTING, FAILED, PENDING, WAITING, Navigator  # noqa: E402

DT = 0.05


class FakeWorld:
    """Robot + bridge + SLAM + LiDAR stand-in: executes a command in `exec_time` s, then answers; a new map every
    `map_period` s; pose at 20 Hz; a (here empty) scan every `scan_period` s. Rotate values are degrees, CCW."""

    def __init__(self, nav: Navigator, start=(-0.7, 0.1, 0.0), exec_time=1.0, map_period=0.5, scan_period=0.1,
                 answer=True, publish_scans=True):
        self.nav, self.exec_time, self.map_period, self.scan_period = nav, exec_time, map_period, scan_period
        self.answer, self.publish_scans = answer, publish_scans
        self.grid, self.info, _ = synthetic_map()
        self.x, self.y, self.yaw = start
        self.t = 0.0
        self.busy_until = None
        self.cmd = None
        self.sent = []  # (t, kind, value)
        self.next_map = 0.0
        self.next_scan = 0.0

    def run(self, seconds: float, until=None):
        for _ in range(int(round(seconds / DT))):
            self.t = round(self.t + DT, 6)
            if self.busy_until is not None and self.t >= self.busy_until:
                self._execute(self.cmd)
                self.busy_until = None
                if self.answer:
                    self.nav.on_result(True, "succeeded", self.t, self.cmd.kind)
            if self.t >= self.next_map:
                self.nav.on_map(self.grid, self.info, self.t)
                self.next_map = self.t + self.map_period
            if self.publish_scans and self.t >= self.next_scan:
                self.nav.on_scan(np.zeros((0, 2)), self.t)
                self.next_scan = self.t + self.scan_period
            self.nav.on_pose(self.x, self.y, self.yaw, self.t)
            cmd = self.nav.update(self.t)
            if cmd is not None:
                assert self.busy_until is None, "two commands at once"
                self.sent.append((self.t, cmd.kind, cmd.value))
                self.cmd = cmd
                self.busy_until = self.t + self.exec_time
            if until is not None and until(self.nav):
                return

    def _execute(self, cmd):
        if cmd.kind == "move":
            self.x += cmd.value * math.cos(self.yaw)
            self.y += cmd.value * math.sin(self.yaw)
        else:
            a = self.yaw + math.radians(cmd.value)
            self.yaw = math.atan2(math.sin(a), math.cos(a))


def force(nav: Navigator, a_rot: float, a_move: float) -> None:
    nav.decider.policy_output = lambda obs, advance=True: np.array([a_rot, a_move], dtype=np.float32)


def make_nav(**kw):
    logs = []
    aborts = []
    nav = Navigator(BennyDecider(), log=lambda lvl, msg: logs.append((lvl, msg)),
                    on_abort=lambda reason, busy: aborts.append((reason, busy)), **kw)
    return nav, logs, aborts


def test_auto_mode_reaches_goal():
    nav, logs, aborts = make_nav(mode="auto")
    w = FakeWorld(nav)
    assert nav.set_goal(0.75, 0.15, w.t) is None
    w.run(200.0, until=lambda n: n.state in (DONE, FAILED))
    assert nav.state == DONE, (nav.last_error, logs[-5:])
    assert math.hypot(w.x - 0.75, w.y - 0.15) < 0.15
    assert not aborts and 1 <= len(w.sent) < 60
    assert all(0.0 < v <= 0.5 for _, k, v in w.sent if k == "move")
    assert all(abs(v) <= 180.0 for _, k, v in w.sent if k == "rotate")


def test_rotation_then_move_then_fresh_scan():
    nav, _, _ = make_nav(mode="auto")
    force(nav, 0.5, 0.6)  # +90 deg, then 0.40 m
    w = FakeWorld(nav, start=(-0.5, -0.5, 0.0), exec_time=1.0, scan_period=0.3)
    nav.set_goal(0.5, 0.5, w.t)
    w.run(1.0)
    assert [k for _, k, _ in w.sent] == ["rotate"] and nav.state == EXECUTING
    t_rot = w.sent[0][0]
    w.run(5.0, until=lambda n: len(w.sent) == 2)  # rotation done -> the move goes out at once (no scan / map wait)
    assert [k for _, k, _ in w.sent] == ["rotate", "move"] and abs(w.sent[1][2] - 0.40) < 1e-6
    assert w.sent[1][0] - (t_rot + 1.0) < 2 * DT + 1e-6  # one tick for a pose taken after the rotation
    t_move = w.sent[1][0]
    w.run(5.0, until=lambda n: len(w.sent) == 3)
    t_next = w.sent[2][0]
    # after the move the next decision waits for a pose AND a scan newer than the result (scans every 0.3 s)
    assert 1.0 + DT - 1e-6 <= t_next - t_move <= 1.0 + 0.3 + DT + 1e-6, t_next - t_move


def test_scan_wait_timeout():
    nav, _, _ = make_nav(mode="auto", scan_wait_timeout=0.5)
    force(nav, 0.2, -1.0)  # rotations only
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(0.3)
    assert len(w.sent) == 1
    w.publish_scans = False  # the LiDAR stops: decide anyway 0.5 s after the result
    w.run(1.2)
    assert len(w.sent) == 1
    w.run(0.5)
    assert len(w.sent) == 2


def test_step_mode_needs_approval():
    nav, _, _ = make_nav(mode="step")
    force(nav, 0.25, 0.0)
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(2.0)
    assert nav.state == PENDING and not w.sent and nav.pending is not None
    assert nav.approve()
    w.run(0.1)
    assert len(w.sent) == 1 and nav.state == EXECUTING
    assert not nav.approve()
    w.run(1.1)
    assert [k for _, k, _ in w.sent] == ["rotate", "move"]  # the rest of the approved decision follows


def test_dry_run_never_sends():
    nav, logs, _ = make_nav(mode="dry_run")
    w = FakeWorld(nav, map_period=1.0)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(2.0)
    assert not w.sent and nav.state == WAITING
    assert sum(m.startswith("[dry_run]") for _, m in logs) == 2


def test_result_timeout_aborts_and_requests_cancel():
    nav, _, aborts = make_nav(mode="auto", result_timeout=5.0)
    w = FakeWorld(nav, answer=False)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(10.0)
    assert nav.state == FAILED and len(w.sent) == 1
    assert aborts and aborts[0][1] is True


def test_failed_result_stops():
    nav, _, aborts = make_nav(mode="auto")
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(0.2)
    nav.on_result(False, "robot rejected or failed move", w.t, w.cmd.kind)
    w.busy_until = None
    w.run(3.0)
    assert nav.state == FAILED and len(w.sent) == 1 and aborts[0][1] is False


def test_other_result_types_ignored():
    nav, _, _ = make_nav(mode="auto")
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(0.2)
    nav.on_result(False, "cancelled", w.t, "configure")
    assert nav.state == EXECUTING


def test_goal_validation():
    nav, _, _ = make_nav()
    FakeWorld(nav).run(0.1)
    assert "outside" in nav.goal_problem(0.95, 0.0)
    assert "outside" in nav.goal_problem(0.0, 0.95)
    assert "occupied" in nav.goal_problem(0.0, 0.2)
    assert nav.goal_problem(0.75, 0.15) is None
    assert nav.set_goal(2.0, 0.0, 0.0) is not None and nav.goal is None


def test_leaving_arena_stops():
    nav, _, _ = make_nav(mode="auto")
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.x = 1.2
    w.run(0.5)
    assert nav.state == FAILED and "left the arena" in nav.last_error and not w.sent


def test_stuck_when_nothing_moves():
    nav, _, _ = make_nav(mode="auto")
    force(nav, 0.0, -1.0)  # the policy neither turns nor moves
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(30.0, until=lambda n: n.state == FAILED)
    assert nav.state == FAILED and "stuck" in nav.last_error and not w.sent


def test_new_goal_during_a_command_resets_the_policy_memory():
    nav, _, _ = make_nav(mode="auto")
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(0.3)
    assert nav.state == EXECUTING and nav.decider.prev_action is not None
    nav.set_goal(-0.5, 0.5, w.t)
    assert nav.decider.prev_action is None
    if nav.decider.recurrent:
        assert not nav.decider.hidden.any()
    w.run(3.0)
    assert len(w.sent) >= 2 and nav.goal == (-0.5, 0.5)


def test_result_of_the_other_command_type_is_ignored():
    nav, _, _ = make_nav(mode="auto")
    force(nav, 0.5, 0.6)  # rotate first
    w = FakeWorld(nav)
    nav.set_goal(0.75, 0.15, w.t)
    w.run(0.2)
    assert w.cmd.kind == "rotate" and nav.state == EXECUTING
    nav.on_result(True, "succeeded", w.t, "move")  # e.g. a late result of an abandoned move
    assert nav.state == EXECUTING
