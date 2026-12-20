"""Helpers shared by the nodes."""

import bisect
import math
import threading

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from .frames import quaternion, wrap

SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
KEYS = ("x", "y", "z", "vx", "vy", "vz", "p", "q", "r")


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def to_stamp(t):
    s = int(t)
    return Time(sec=s, nanosec=int((t - s) * 1e9))


def run(make):
    """Starts one node and ends quietly."""
    rclpy.init()
    node = make()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


def to_odometry(s, t):
    """State of the autopilot -> message. Velocities are in the local frame, turn rates in body
    axes.
    """
    m = Odometry()
    m.header.stamp, m.header.frame_id, m.child_frame_id = to_stamp(t), "local", "base_link"
    p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
    p.x, p.y, p.z = s["x"], s["y"], s["z"]
    q.w, q.x, q.y, q.z = (float(k) for k in quaternion(s["roll"], s["pitch"], s["yaw"]))
    v.linear.x, v.linear.y, v.linear.z = s["vx"], s["vy"], s["vz"]
    v.angular.x, v.angular.y, v.angular.z = s["p"], s["q"], s["r"]
    return m


def from_odometry(m):
    p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return dict(
        x=p.x, y=p.y, z=p.z, roll=roll, pitch=pitch, yaw=yaw, vx=v.linear.x, vy=v.linear.y,
        vz=v.linear.z, p=v.angular.x, q=v.angular.y, r=v.angular.z,
    )


def listen(name, kind, topic, callback, depth=20):
    """Subscription in a thread of its own, for messages that must not wait until a long
    calculation in the node is over.
    """
    node, executor = Node(name), SingleThreadedExecutor()
    node.create_subscription(kind, topic, callback, depth)
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    threading.Thread(target=spin, daemon=True).start()
    return node


class History:
    """Own motion of the last seconds: where the vessel was, and how it leaned, when a picture or a
    scan was taken.
    """

    def __init__(self, span=4.0):
        self.span, self.t, self.s, self.lock = span, [], [], threading.Lock()

    def add(self, t, s):
        with self.lock:
            if self.t and t <= self.t[-1]:
                return
            self.t.append(t)
            self.s.append(s)
            while self.t[-1] - self.t[0] > self.span:
                self.t.pop(0)
                self.s.pop(0)

    def covers(self, t):
        with self.lock:
            return bool(self.t) and self.t[0] <= t <= self.t[-1]

    def at(self, t):
        with self.lock:
            if not self.t:
                return None
            i = bisect.bisect(self.t, t)
            if i == 0:
                return self.s[0]
            if i == len(self.t):
                return self.s[-1]
            a, b = self.s[i - 1], self.s[i]
            f = (t - self.t[i - 1]) / (self.t[i] - self.t[i - 1])
        out = {k: a[k] + f * (b[k] - a[k]) for k in KEYS}
        out.update({k: wrap(a[k] + f * wrap(b[k] - a[k])) for k in ("roll", "pitch", "yaw")})
        return out
