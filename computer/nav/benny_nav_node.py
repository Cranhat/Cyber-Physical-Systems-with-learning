#!/usr/bin/env python3
import math
import os
import sys

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

GOAL_EDGE_MARGIN = 0.15
GOAL_OBSTACLE_MARGIN = 0.22


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def import_decider():
    root = os.environ.get("BENNY_NAV_ROOT", "")
    if root:
        sys.path.insert(0, root)
    from benny_nav.deploy import BennyDecider, scan_to_points  # noqa: E402 - path set above

    return BennyDecider, scan_to_points


class BennyNavNode(Node):
    def __init__(self):
        super().__init__("benny_nav")
        model_path = self.declare_parameter("model_path", "").value
        bridge = self.declare_parameter("bridge", "/robot_bridge").value
        self.map_frame = self.declare_parameter("map_frame_id", "map").value
        self.result_timeout = self.declare_parameter("result_timeout", 30.0).value
        self.max_steps = self.declare_parameter("max_steps", 150).value
        # [s] after the last command of a decision, wait at most this long for a /scan newer than its result (the
        # latest scan is drawn into the map before the decision, so new obstacles are seen at once). The map itself
        # is never awaited: the latest /map is used.
        self.scan_wait_timeout = float(self.declare_parameter("scan_wait_timeout", 0.5).value)
        self.scan_max_age = float(self.declare_parameter("scan_max_age", 1.0).value)  # [s] older scans are not used
        self.scan_stale_warned = False
        arena = {
            "ARENA_CENTER_X": self.declare_parameter("arena_center_x", 0.0).value,
            "ARENA_CENTER_Y": self.declare_parameter("arena_center_y", 0.0).value,
            "ARENA_YAW_DEG": self.declare_parameter("arena_yaw_deg", 0.0).value,
        }

        try:
            BennyDecider, self.scan_to_points = import_decider()
        except ImportError as e:
            raise SystemExit(f"benny_nav: cannot import benny_nav.deploy ({e}); BENNY_NAV_ROOT must be the repository "
                             "root, numpy and onnxruntime must be installed")
        # the bridge takes rotate in degrees, positive = counter-clockwise (it flips the sign for the robot)
        self.decider = BennyDecider(model_path or None, ROTATE_UNIT="deg", ROTATE_SIGN=1, **arena)
        cfg = self.decider.cfg
        self.arena_center = (cfg["ARENA_CENTER_X"], cfg["ARENA_CENTER_Y"])
        self.arena_yaw = math.radians(cfg["ARENA_YAW_DEG"])
        self.arena_half = (cfg["ARENA_SIZE_X"] / 2.0, cfg["ARENA_SIZE_Y"] / 2.0)
        self.success_radius = cfg["SUCCESS_RADIUS"]

        self.map = None
        self.pose = None          # (x, y, yaw) in the map frame
        self.pose_stamp = None
        self.vel = (0.0, 0.0)
        self.goal = None          # (x, y) in the map frame
        self.busy = False         # a command was sent, waiting for its result
        self.sent_at = None
        self.ready_after = None   # pose and scan must be newer than this (end of the last command)
        self.queue = []           # commands of the current decision still to send: [("rotate", deg), ("move", m)]
        self.sent_kind = None     # "move" | "rotate": the command in flight
        self.scan_points = None   # latest /scan as map-frame points
        self.scan_stamp = None
        self.steps = 0
        self.waiting_logged = False
        self.state = "IDLE"

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(DiagnosticStatus, "~/status", latched)
        self.markers_pub = self.create_publisher(MarkerArray, "~/markers", latched)  # arena + goal for RViz
        self.move_pub = self.create_publisher(Float32, f"{bridge}/move", 10)
        self.rotate_pub = self.create_publisher(Float32, f"{bridge}/rotate", 10)
        # slam_toolbox publishes /map reliable + transient local
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(PoseStamped, f"{bridge}/pose", self.on_pose, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_warned = False
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.cancel_client = self.create_client(Trigger, f"{bridge}/cancel")
        self.create_subscription(TwistStamped, f"{bridge}/velocity", self.on_velocity, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_subscription(DiagnosticStatus, f"{bridge}/result", self.on_result,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.create_service(Trigger, "~/stop", self.on_stop)
        self.create_timer(0.1, self.on_timer)
        self.set_state("IDLE", "waiting for a goal on /goal_pose")
        self.publish_markers()
        self.get_logger().info(
            f"policy loaded, arena {2 * self.arena_half[0]:.1f} x {2 * self.arena_half[1]:.1f} m centred at "
            f"({self.arena_center[0]:.2f}, {self.arena_center[1]:.2f}) in {self.map_frame}, "
            "decisions: rotate +-180 deg then move 0..0.5 m (recurrent policy), scan overlay "
            f"{'on' if cfg['SCAN_OVERLAY'] else 'off'}, safety filter {'on' if cfg['SAFETY_FILTER'] else 'off'}")

    # ---- helpers ----

    def now(self):
        return self.get_clock().now()

    def to_arena(self, x, y):
        dx, dy = x - self.arena_center[0], y - self.arena_center[1]
        c, s = math.cos(self.arena_yaw), math.sin(self.arena_yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def edge_distance(self, x, y):
        """Distance to the arena edge, negative outside."""
        ax, ay = self.to_arena(x, y)
        return min(self.arena_half[0] - abs(ax), self.arena_half[1] - abs(ay))

    def to_map(self, ax, ay):
        c, s = math.cos(self.arena_yaw), math.sin(self.arena_yaw)
        return self.arena_center[0] + c * ax - s * ay, self.arena_center[1] + s * ax + c * ay

    def outline(self, marker_id, margin, rgba, width):
        """Arena rectangle shrunk by `margin` as a closed line in the map frame."""
        m = Marker()
        m.header.frame_id = self.map_frame  # stamp 0: RViz uses the latest TF
        m.ns, m.id, m.type, m.action = "arena", marker_id, Marker.LINE_STRIP, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        hx, hy = self.arena_half[0] - margin, self.arena_half[1] - margin
        for ax, ay in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy), (hx, hy)):
            x, y = self.to_map(ax, ay)
            m.points.append(Point(x=x, y=y, z=0.01))
        return m

    def publish_markers(self):
        """Arena border (green), area for goals (yellow, GOAL_EDGE_MARGIN inside), goal (disc of SUCCESS_RADIUS)."""
        goal = Marker()
        goal.header.frame_id = self.map_frame
        goal.ns, goal.id = "goal", 0
        if self.goal is None:
            goal.action = Marker.DELETE
        else:
            goal.type, goal.action = Marker.CYLINDER, Marker.ADD
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = self.goal[0], self.goal[1], 0.01
            goal.pose.orientation.w = 1.0
            goal.scale.x = goal.scale.y = 2.0 * self.success_radius
            goal.scale.z = 0.01
            goal.color.r, goal.color.g, goal.color.b, goal.color.a = 0.2, 0.6, 1.0, 0.6
        self.markers_pub.publish(MarkerArray(markers=[
            self.outline(0, 0.0, (0.1, 0.9, 0.1, 1.0), 0.02),
            self.outline(1, GOAL_EDGE_MARGIN, (1.0, 0.85, 0.1, 0.8), 0.01),
            goal,
        ]))

    def set_state(self, state, message):
        self.state = state
        m = DiagnosticStatus()
        m.name = "benny_nav"
        m.level = {"FAILED": DiagnosticStatus.ERROR, "STOPPED": DiagnosticStatus.WARN}.get(state, DiagnosticStatus.OK)
        m.message = f"{state}: {message}"
        values = {"state": state, "steps": str(self.steps)}
        if self.goal is not None:
            values["goal"] = f"{self.goal[0]:.3f} {self.goal[1]:.3f}"
        if self.goal is not None and self.pose is not None:
            values["distance_to_goal"] = f"{math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1]):.3f}"
        m.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        self.status_pub.publish(m)

    def finish(self, state, message):
        log = self.get_logger().error if state == "FAILED" else self.get_logger().info
        log(f"navigation {state}: {message}")
        self.set_state(state, message)
        self.goal = None  # a command still running on the robot keeps busy = True until its result arrives
        self.queue = []
        self.publish_markers()

    # ---- callbacks ----

    def on_map(self, msg):
        self.map = msg
        self.try_decide()

    def on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation))
        self.pose_stamp = Time.from_msg(msg.header.stamp)

    def on_scan(self, scan):
        try:  # latest pose of the scan frame in the map (the robot is at rest when a decision is made)
            t = self.tf_buffer.lookup_transform(self.map_frame, scan.header.frame_id, Time())
        except Exception as e:  # noqa: BLE001
            if not self.tf_warned:
                self.tf_warned = True
                self.get_logger().warn(f"no TF {self.map_frame} -> {scan.header.frame_id} ({e}): deciding without the "
                                       "latest scan until it is available")
            return
        if self.tf_warned:
            self.tf_warned = False
            self.get_logger().info(f"TF {self.map_frame} -> {scan.header.frame_id} available again")
        tr = t.transform
        self.scan_points = self.scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment, tr.translation.x,
                                               tr.translation.y, yaw_of(tr.rotation), scan.range_min,
                                               min(scan.range_max, 3.0))
        stamp = Time.from_msg(scan.header.stamp)
        self.scan_stamp = stamp if stamp.nanoseconds > 0 else self.now()

    def on_velocity(self, msg):
        self.vel = (msg.twist.linear.x, msg.twist.angular.z)

    def on_goal(self, msg):
        frame = msg.header.frame_id or self.map_frame
        if frame != self.map_frame:
            self.get_logger().error(f"goal rejected: frame '{frame}', needs '{self.map_frame}'")
            return
        x, y = msg.pose.position.x, msg.pose.position.y
        edge = self.edge_distance(x, y)
        if edge < 0.0:
            self.get_logger().error(f"goal rejected: ({x:.2f}, {y:.2f}) is outside the arena")
            return
        if edge < GOAL_EDGE_MARGIN:
            self.get_logger().warn(f"goal ({x:.2f}, {y:.2f}) is {edge:.2f} m from the arena edge "
                                   f"(trained with >= {GOAL_EDGE_MARGIN} m)")
        if self.map is not None:
            info = self.map.info
            grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
            clear = self.decider.obstacle_clearance(
                grid, (info.resolution, info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation)),
                (x, y))
            if clear < GOAL_OBSTACLE_MARGIN:
                self.get_logger().warn(f"goal ({x:.2f}, {y:.2f}) is {clear:.2f} m from an obstacle in the map "
                                       f"(trained with >= {GOAL_OBSTACLE_MARGIN} m; the robot may stop short of it)")
        if self.busy:
            self.get_logger().info("new goal: the current step finishes first")
        self.goal = (x, y)
        self.decider.reset()
        self.steps = 0
        self.queue = []
        self.ready_after = self.now()  # decide on a pose / scan taken after the goal was given
        self.waiting_logged = False
        self.get_logger().info(f"new goal ({x:.2f}, {y:.2f})")
        self.set_state("NAVIGATING", f"goal ({x:.2f}, {y:.2f})")
        self.publish_markers()
        self.try_decide()

    def on_result(self, msg):
        values = {kv.key: kv.value for kv in msg.values}
        if not self.busy or values.get("type") != self.sent_kind:
            return  # not the result of our command in flight (cancel / configure / other clients)
        self.busy = False
        if self.goal is None:
            return  # navigation was stopped while this command was running
        if msg.level != DiagnosticStatus.OK:
            self.finish("FAILED", f"{values.get('description', msg.name)}: {msg.message}")
            return
        self.ready_after = self.now()  # the pose (and the scan) must show the robot after this command
        if self.queue:  # the move after the rotation: re-checked from the pose actually reached (try_decide)
            self.try_decide()
            return
        self.waiting_logged = False
        self.try_decide()

    def on_stop(self, _request, response):
        if self.goal is None:
            response.success, response.message = True, "not navigating"
        else:
            self.finish("STOPPED", "stopped by ~/stop" + (" (the current step still finishes)" if self.busy else ""))
            response.success, response.message = True, "navigation stopped"
        return response

    def on_timer(self):
        if self.busy and (self.now() - self.sent_at).nanoseconds * 1e-9 > self.result_timeout:
            self.busy = False  # give up on this command, otherwise no new goal could ever start
            self.queue = []
            if self.cancel_client.service_is_ready():  # make sure the robot is not still executing it
                self.cancel_client.call_async(Trigger.Request())
            if self.goal is not None:
                self.finish("FAILED", f"no result for {self.result_timeout:.0f} s (is robot_bridge running?)")
            return
        self.try_decide()  # the scan-wait timeout expires without any new message
        if self.goal is not None and not self.busy and not self.waiting_logged and \
                (self.now() - self.ready_after).nanoseconds * 1e-9 > 5.0:
            self.waiting_logged = True
            missing = "/map (is slam_toolbox running?)" if self.map is None else "/robot_bridge/pose"
            self.get_logger().warn(f"waiting for a fresh {missing}")

    # ---- decision ----

    def try_decide(self):
        if self.goal is None or self.busy or self.map is None or self.pose is None:
            return
        if self.pose_stamp <= self.ready_after:
            return  # pose from before the end of the last command
        if self.queue:  # the move of the current decision, after its rotation
            self.send_queued_move()
            return
        if self.scan_stamp is not None and self.scan_stamp <= self.ready_after and \
                (self.now() - self.ready_after).nanoseconds * 1e-9 < self.scan_wait_timeout:
            return  # wait a little for a scan taken after the robot stopped

        x, y, _ = self.pose
        if self.edge_distance(x, y) < 0.0:
            self.finish("FAILED", f"robot ({x:.2f}, {y:.2f}) left the arena")
            return
        if self.steps >= self.max_steps:
            self.finish("FAILED", f"goal not reached in {self.max_steps} steps")
            return

        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        map_info = (info.resolution, info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation))
        d = self.decider.decide(grid, map_info, self.pose, self.vel, None, self.goal, scan_points=self.usable_scan())
        if d.kind == "done":
            self.finish("DONE", f"goal reached after {self.steps} steps ({d.distance_to_goal:.2f} m from it)")
            return
        self.steps += 1
        if self.decider.blocked_streak >= self.decider.cfg["SAFETY_MAX_BLOCKED"]:
            self.finish("FAILED", f"stuck: no move for {self.decider.blocked_streak} decisions in a row (safety filter "
                                  "/ obstacle too close / passage too narrow)")
            return
        what = " + ".join(f"{k} {v:+.3g} {'m' if k == 'move' else 'deg'}" for k, v in d.commands) or "wait"
        if d.shortened:
            what += f" (safety filter shortened the move {d.requested_move_m:.2f} -> {d.move_m:.2f} m)"
        self.get_logger().info(f"step {self.steps}: {what} ({d.distance_to_goal:.2f} m to the goal)")
        self.set_state("NAVIGATING", f"step {self.steps}: {what}")
        if d.kind == "wait":  # nothing to execute this time: decide again on the next fresh pose / scan
            self.ready_after = self.now()
            return
        self.queue = list(d.commands)
        self.send_next()

    def usable_scan(self):
        """The latest scan points, or None if no scan arrived for scan_max_age (no scan overlay then)."""
        if self.scan_stamp is None:
            return None
        age = (self.now() - self.scan_stamp).nanoseconds * 1e-9
        if age > self.scan_max_age:
            if not self.scan_stale_warned:
                self.scan_stale_warned = True
                self.get_logger().warn(f"no /scan for {age:.1f} s: deciding without the latest scan")
            return None
        self.scan_stale_warned = False
        return self.scan_points

    def send_queued_move(self):
        kind, value = self.queue[0]
        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        map_info = (info.resolution, info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation))
        move = self.decider.confirm_move(grid, map_info, self.pose, value, self.usable_scan())
        if move < value - 1e-9:
            self.get_logger().info(f"safety filter after the rotation: move {value:.2f} -> {move:.2f} m")
        if move == 0.0:
            self.queue = []  # nothing to drive: decide again on a fresh scan
            self.try_decide()
            return
        self.queue[0] = (kind, move)
        self.send_next()

    def send_next(self):
        kind, value = self.queue.pop(0)
        self.busy = True
        self.sent_at = self.now()
        self.sent_kind = kind
        (self.move_pub if kind == "move" else self.rotate_pub).publish(Float32(data=float(value)))


def main():
    rclpy.init()
    try:
        node = BennyNavNode()
    except SystemExit as e:
        print(e, file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
