"""ROS 2 client of robot_bridge (computer/): the robot stays connected to the bridge only.

  ~/enter_debug, ~/reboot  std_srvs/Trigger, answer "sent as request #N"
  ~/configure              diagnostic_msgs/KeyValue, value "0x<bits>"
  ~/settings               all settings after enter_debug, value "<text> (0x<bits>)"
  ~/result                 one message per request, name = request id (configure: key, value "<text> (0x<bits>)")
  ~/status                 bridge + robot state
"""
import re
import threading
from collections import deque

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

TIMEOUT = 5.0  # s, for one request (bridge timeout of a request is 3 s)
KEEP_RESULTS = 50  # newest results kept, ~/result also carries move/rotate of other clients


class BridgeError(Exception):
    pass


def _values(msg):
    return {kv.key: kv.value for kv in msg.values}


def _bits(text):
    """Raw bits of a bridge value "<text> (0x<bits>)", None when there are none."""
    raw = re.search(r"\((0x[0-9a-fA-F]+)\)$", text)
    return int(raw.group(1), 16) if raw else None


class Bridge(Node):
    def __init__(self, bridge="/robot_bridge"):
        super().__init__("configurator")
        self.cond = threading.Condition()
        self.settings = {}          # key -> bits, last full set
        self.settings_version = 0
        self.results = {}           # request id -> DiagnosticStatus
        self.configure_results = deque(maxlen=KEEP_RESULTS)  # configure has no id known here
        self.status = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(DiagnosticStatus, f"{bridge}/settings", self._on_settings, latched)
        self.create_subscription(DiagnosticStatus, f"{bridge}/status", self._on_status, latched)
        self.create_subscription(DiagnosticStatus, f"{bridge}/result", self._on_result,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.configure_pub = self.create_publisher(KeyValue, f"{bridge}/configure", 10)
        self.debug_srv = self.create_client(Trigger, f"{bridge}/enter_debug")
        self.reboot_srv = self.create_client(Trigger, f"{bridge}/reboot")

    # ---- callbacks (executor thread) ----

    def _on_settings(self, msg):
        settings = {key: bits for key, value in _values(msg).items() if (bits := _bits(value)) is not None}
        with self.cond:
            self.settings = settings
            self.settings_version += 1
            self.cond.notify_all()

    def _on_status(self, msg):
        with self.cond:
            self.status = msg

    def _on_result(self, msg):
        with self.cond:
            if msg.name.isdigit():
                self.results[int(msg.name)] = msg
                while len(self.results) > KEEP_RESULTS:
                    del self.results[next(iter(self.results))]  # oldest first (insertion order)
            if _values(msg).get("type") == "configure":
                self.configure_results.append(msg)
            self.cond.notify_all()

    # ---- requests (web threads) ----

    def _wait(self, condition, what):
        with self.cond:
            if not self.cond.wait_for(condition, TIMEOUT):
                raise BridgeError(f"{what}: no answer in {TIMEOUT:.0f} s (is robot_bridge running?)")

    def _trigger(self, client, what):
        """Calls the service, waits for the robot's result. Returns the result message."""
        if not client.wait_for_service(timeout_sec=1.0):
            raise BridgeError("robot_bridge is not running")
        done = threading.Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(TIMEOUT):
            raise BridgeError(f"{what}: robot_bridge did not answer")
        answer = future.result()
        if not answer.success:
            raise BridgeError(f"{what}: {answer.message}")
        request_id = int(re.search(r"#(\d+)", answer.message).group(1))
        self._wait(lambda: request_id in self.results, what)
        result = self.results.pop(request_id)
        if result.level != DiagnosticStatus.OK:
            raise BridgeError(f"{what} failed: {result.message}")
        return result

    def state(self):
        with self.cond:
            if self.status is None:
                return {"bridge": "robot_bridge not running", "robot": ""}
            return {"bridge": self.status.message, "robot": _values(self.status).get("robot_state", "")}

    def enter_debug(self):
        version = self.settings_version
        self._trigger(self.debug_srv, "enter debug")
        # settings are published before the result, but on another topic
        self._wait(lambda: self.settings_version > version, "settings")
        with self.cond:
            return dict(self.settings)

    def configure(self, key, bits):
        """Returns None when stored, otherwise the reason."""
        # old results of this key (a configure that timed out) are not the answer to this one
        with self.cond:
            for old in [r for r in self.configure_results if _values(r).get("key") == key]:
                self.configure_results.remove(old)
        self.configure_pub.publish(KeyValue(key=key, value=f"0x{bits:08x}"))

        # key and value: a late result of the timed out configure can still come
        def answer():
            return next((r for r in self.configure_results
                         if _values(r).get("key") == key and _bits(_values(r).get("value", "")) == bits), None)

        try:
            self._wait(lambda: answer() is not None, f"configure {key}")
        except BridgeError as e:
            return f"{e} - see the robot_bridge log (configure is refused there when the robot is not in DEBUG)"
        with self.cond:
            result = answer()
            self.configure_results.remove(result)
        if result.level != DiagnosticStatus.OK:
            return result.message
        with self.cond:
            self.settings[key] = bits
        return None

    def reboot(self):
        self._trigger(self.reboot_srv, "reboot")
