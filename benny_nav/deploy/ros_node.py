"""ROS 2 navigation node built on ``navigator.Navigator``.

    pip install --break-system-packages numpy onnxruntime
    python3 -m benny_nav.deploy.ros_node --ros-args -p mode:=auto   # modes: step (default), auto, dry_run

in : /map, /scan, /goal_pose, /robot_bridge/{pose, velocity, result}
out: /robot_bridge/move [m], /robot_bridge/rotate [deg, CCW], ~/state
srv: ~/step (approve in step mode; Enter in the terminal does the same), ~/stop (also cancels on the robot)

/robot_bridge/heading is not used because it is in the odom frame.
"""

from __future__ import annotations

import math
import sys
import threading
from pathlib import Path

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    __package__ = "benny_nav.deploy"  # noqa: A001

import rclpy  # noqa: E402
from diagnostic_msgs.msg import DiagnosticStatus  # noqa: E402
from geometry_msgs.msg import PoseStamped, TwistStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_msgs.msg import Float32, String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from benny_nav.deploy import BennyDecider, MapInfo, scan_to_points  # noqa: E402
from benny_nav.deploy import config as default_config  # noqa: E402
from benny_nav.deploy.navigator import EXECUTING, PENDING, Navigator  # noqa: E402


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def seconds(t: Time) -> float:
    return t.nanoseconds * 1e-9


class BennyNavNode(Node):
    def __init__(self):
        super().__init__("benny_nav")
        p = self.declare_parameter
        mode = p("mode", "step").value
        bridge = p("bridge_ns", "/robot_bridge").value.rstrip("/")
        self.cancel_on_abort = bool(p("cancel_on_abort", True).value)
        overrides = {
            "ARENA_CENTER_X": float(p("arena_center_x", float(default_config.ARENA_CENTER_X)).value),
            "ARENA_CENTER_Y": float(p("arena_center_y", float(default_config.ARENA_CENTER_Y)).value),
            "ARENA_YAW_DEG": float(p("arena_yaw_deg", float(default_config.ARENA_YAW_DEG)).value),
            "ROTATE_SIGN": int(p("rotate_sign", int(default_config.ROTATE_SIGN)).value),
        }
        self.decider = BennyDecider(**overrides)
        self.nav = Navigator(
            self.decider,
            mode=mode,
            max_decisions=int(p("max_decisions", 150).value),
            result_timeout=float(p("result_timeout", 25.0).value),
            scan_wait_timeout=float(p("scan_wait_timeout", 0.5).value),
            pose_max_age=float(p("pose_max_age", 1.0).value),
            goal_margin=float(p("goal_margin", 0.15).value),
            log=self._log,
            on_abort=self._on_abort,
        )

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.map_frame = p("map_frame_id", "map").value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self._tf_warned = False
        self.create_subscription(PoseStamped, f"{bridge}/pose", self._on_pose, 10)
        self.create_subscription(TwistStamped, f"{bridge}/velocity", self._on_velocity, 10)
        self.create_subscription(DiagnosticStatus, f"{bridge}/result", self._on_result, 50)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal, 10)
        self.pub_move = self.create_publisher(Float32, f"{bridge}/move", 10)
        self.pub_rotate = self.create_publisher(Float32, f"{bridge}/rotate", 10)
        self.pub_state = self.create_publisher(String, "~/state", state_qos)
        self.create_service(Trigger, "~/step", self._srv_step)
        self.create_service(Trigger, "~/stop", self._srv_stop)
        self.cancel_client = self.create_client(Trigger, f"{bridge}/cancel")

        self._lock = threading.Lock()
        self._stdin_cmds: list[str] = []
        self._last_state = None
        self.create_timer(0.1, self._tick)
        if mode == "step" and sys.stdin is not None and sys.stdin.isatty():
            threading.Thread(target=self._stdin_loop, daemon=True).start()
            self.get_logger().info("step mode: Enter = execute the pending command, 's' + Enter = stop")
        self.get_logger().info(
            f"benny_nav ready: mode {mode}, arena centre ({overrides['ARENA_CENTER_X']:+.2f}, "
            f"{overrides['ARENA_CENTER_Y']:+.2f}) yaw {overrides['ARENA_YAW_DEG']:+.1f} deg, "
            f"rotate_sign {overrides['ROTATE_SIGN']:+d}. Waiting for /goal_pose.")
        self._publish_state()


    def _now(self) -> float:
        return seconds(self.get_clock().now())

    def _stamp(self, header) -> float:
        t = seconds(Time.from_msg(header.stamp))
        return t if t > 0.0 else self._now()

    def _on_map(self, m: OccupancyGrid) -> None:
        info = m.info
        grid = np.asarray(m.data, dtype=np.int8).reshape(info.height, info.width)
        map_info = MapInfo(info.resolution, info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation))
        self.nav.on_map(grid, map_info, self._stamp(m.header))

    def _on_scan(self, scan: LaserScan) -> None:
        try:  # latest TF is fine: the robot is at rest when a decision is made
            t = self.tf_buffer.lookup_transform(self.map_frame, scan.header.frame_id, Time())
        except Exception as e:  # noqa: BLE001
            if not self._tf_warned:
                self._tf_warned = True
                self.get_logger().warn(f"no TF {self.map_frame} -> {scan.header.frame_id} ({e}): deciding without "
                                       "the scan overlay until it is available")
            return
        if self._tf_warned:
            self._tf_warned = False
            self.get_logger().info(f"TF {self.map_frame} -> {scan.header.frame_id} available again")
        tr = t.transform
        pts = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment, tr.translation.x, tr.translation.y,
                             yaw_of(tr.rotation), scan.range_min, min(scan.range_max, 3.0))
        self.nav.on_scan(pts, self._stamp(scan.header))

    def _on_pose(self, p: PoseStamped) -> None:
        q = p.pose.orientation
        self.nav.on_pose(p.pose.position.x, p.pose.position.y, yaw_of(q), self._stamp(p.header))

    def _on_velocity(self, t: TwistStamped) -> None:
        self.nav.on_velocity(t.twist.linear.x, t.twist.angular.z)

    def _on_goal(self, g: PoseStamped) -> None:
        if g.header.frame_id and g.header.frame_id != "map":
            self.get_logger().warn(f"goal in frame '{g.header.frame_id}', expected 'map': used as map coordinates")
        self.nav.set_goal(g.pose.position.x, g.pose.position.y, self._now())
        self._publish_state()

    def _on_result(self, r: DiagnosticStatus) -> None:
        values = {kv.key: kv.value for kv in r.values}
        ok = r.level == DiagnosticStatus.OK
        self.nav.on_result(ok, r.message, self._now(), values.get("type", ""))
        self._publish_state()

    def _srv_step(self, _req, res):
        res.success = self.nav.approve()
        res.message = "approved" if res.success else f"nothing to approve (state {self.nav.state})"
        return res

    def _srv_stop(self, _req, res):
        self.nav.stop()
        res.success, res.message = True, "stopped"
        return res

    def _stdin_loop(self) -> None:
        for line in sys.stdin:
            with self._lock:
                self._stdin_cmds.append(line.strip().lower())


    def _tick(self) -> None:
        with self._lock:
            cmds, self._stdin_cmds = self._stdin_cmds, []
        for c in cmds:
            if c in ("s", "stop", "q"):
                self.nav.stop()
            elif not self.nav.approve():
                self.get_logger().info(f"nothing to approve (state {self.nav.state})")
        cmd = self.nav.update(self._now())
        if cmd is not None:
            pub = self.pub_move if cmd.kind == "move" else self.pub_rotate
            pub.publish(Float32(data=float(cmd.value)))
        self._publish_state()

    def _publish_state(self) -> None:
        n = self.nav
        text = n.state
        if n.state == PENDING and n.pending is not None:
            text += ": " + " + ".join(f"{k} {v:+.3g}" for k, v in n.pending.commands)
        elif n.state == EXECUTING:
            text += f": command {n.decisions}"
        elif n.last_error:
            text += f": {n.last_error}"
        if text != self._last_state:
            self._last_state = text
            self.pub_state.publish(String(data=text))

    def _log(self, level: str, msg: str) -> None:
        logger = self.get_logger()
        if level == "error":
            logger.error(msg)
        elif level == "warn":
            logger.warn(msg)
        else:
            logger.info(msg)

    def _on_abort(self, reason: str, robot_busy: bool) -> None:
        if robot_busy and self.cancel_on_abort:
            if self.cancel_client.service_is_ready():
                self.cancel_client.call_async(Trigger.Request())
                self.get_logger().warn("cancel sent to the robot")
            else:
                self.get_logger().error("robot_bridge cancel service not available: stop the robot by hand!")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BennyNavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
