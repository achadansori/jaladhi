"""Joins camera and LiDAR, follows the other vessels, applies COLREG and steers: ten RC channels to
the Pixhawk, 10 times a second. The work is done in navigator.py.

The Jetson only steers in mode GUIDED. A person takes over at any time with the mode switch of the
radio or on the web page.
"""

import math

import numpy as np
from geometry_msgs.msg import Point
from jaladhi_msgs.msg import (
    LidarObjects, NavigationStatus, OverrideRC, State, Track, Tracks, VisionObjects
)
from jaladhi_msgs.srv import SendWaypoints
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import SetBool

from .. import vision
from ..colreg import approach
from ..frames import to_local
from ..lidar import MOUNT
from ..navigator import Navigator
from ..pixhawk import channels
from ..ros_util import History, from_odometry, run, seconds


class Navigation(Node):
    def __init__(self):
        super().__init__("navigation_node")
        # platforms from the sea chart: x, y, radius, x, y, radius ...
        flat = self.declare_parameter("chart", [0.0]).value
        chart = [dict(x=x, y=y, radius=r) for x, y, r in zip(flat[::3], flat[1::3], flat[2::3])]
        self.nav = Navigator(speed=self.declare_parameter("cruise_speed", 1.5).value, chart=chart)
        self.nav.enabled = self.declare_parameter("avoidance", True).value
        self.own, self.state = History(), State()
        pub, sub = self.create_publisher, self.create_subscription
        self.steer = pub(OverrideRC, "/mavros/rc/override", 10)
        self.status = pub(NavigationStatus, "/navigation/status", 10)
        self.tracks = pub(Tracks, "/navigation/tracks", 10)
        sub(Odometry, "/mavros/local_position/odom", self.on_odom, 20)
        sub(State, "/mavros/state", lambda m: setattr(self, "state", m), 10)
        sub(VisionObjects, "/vision/objects", self.on_vision, 10)
        sub(LidarObjects, "/lidar/objects", self.on_lidar, 10)
        self.create_service(SendWaypoints, "/navigation/send_waypoints", self.on_waypoints)
        self.create_service(SetBool, "/navigation/avoidance", self.on_switch)
        self.create_timer(0.1, self.step)
        self.count, self.was_active, self.said = 0, False, ""

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # Inputs

    def on_odom(self, m):
        t, s = seconds(m.header.stamp), from_odometry(m)
        self.own.add(t, s)
        self.nav.odometry(t, s)

    def on_vision(self, m):
        t = seconds(m.header.stamp)
        s = self.own.at(t)
        if s is None or m.camera not in vision.CAMERAS:
            return
        eye = vision.camera_place(
            m.camera, (s["roll"], s["pitch"], s["yaw"]), (s["x"], s["y"], s["z"])
        )
        found = [
            dict(
                kind=o.kind,
                score=o.score,
                azimuth=o.azimuth,
                depression=o.depression,
                half_width=o.half_width,
                cut_left=o.cut_left,
                cut_right=o.cut_right,
                bow_seen=o.bow_seen,
                bow_offset=o.bow_offset,
                rough=not math.isfinite(m.horizon_error),
            )
            for o in m.objects
        ]
        self.nav.tracker.camera(t, m.camera, found, eye, s["yaw"] + vision.CAMERAS[m.camera][1])

    def on_lidar(self, m):
        t = seconds(m.header.stamp)
        s = self.own.at(t)
        if s is None:
            return
        found = [
            dict(
                x=o.x, y=o.y, range=o.range, bearing=o.bearing, width=o.width, center_x=o.center_x,
                center_y=o.center_y, points=o.points,
            )
            for o in m.objects
        ]
        c, n = math.cos(s["yaw"]), math.sin(s["yaw"])
        self.nav.tracker.lidar(t, found, (s["x"] + c * MOUNT[0], s["y"] + n * MOUNT[0]))

    def on_waypoints(self, q, r):
        if len(q.latitude) != len(q.longitude):
            r.success, r.message = False, "different number of latitudes and longitudes"
            return r
        points = [to_local(a, b) for a, b in zip(q.latitude, q.longitude)]
        if any(not math.isfinite(v) or abs(v) > 50000 for p in points for v in p):
            r.success, r.message = False, "point outside the working area"
            return r
        ok = self.nav.send(points, float(np.clip(q.speed, 0.0, 2.0)))
        r.success = ok or not points
        r.message = (
            f"waypoints accepted: {len(points)}"
            if ok
            else "route deleted"
            if not points
            else "position not ready yet"
        )
        self.get_logger().info(r.message)
        return r

    def on_switch(self, q, r):
        self.nav.enabled = q.data
        r.success, r.message = True, "avoidance on" if q.data else "avoidance off"
        self.get_logger().warning(r.message)
        return r

    # Output

    def step(self):
        t = self.now()
        want = self.nav.step(t) if self.nav.own else None
        if self.state.mode == "GUIDED":
            # no route: sticks in the middle, the Pixhawk holds the position
            self.send(channels(*want) if want else channels())
        while self.nav.notes:
            self.get_logger().warning(f"{t:.0f} s: {self.nav.notes.pop(0)}")
        if self.nav.situation != self.said:
            self.said = self.nav.situation
            self.get_logger().info(f"{t:.0f} s: {self.said}")
        self.count += 1
        if self.count % 2 == 0 and self.nav.own:
            self.publish(t)

    def send(self, c):
        m = OverrideRC(channels=[int(q) for q in c])
        m.header.stamp = self.get_clock().now().to_msg()
        self.steer.publish(m)

    def publish(self, t):
        n, s = self.nav, self.nav.own
        stamp = self.get_clock().now().to_msg()
        m = NavigationStatus(
            active=n.active, situation=n.situation, offset=float(n.offset),
            throttle=float(n.throttle), cost=float(n.cost),
        )
        m.header.stamp, m.header.frame_id = stamp, "local"
        route = n.route
        m.waypoints = max(len(route.points) - 1, 0)
        m.waypoint = min(route.leg + 1, m.waypoints)
        m.route = [Point(x=float(x), y=float(y)) for x, y in route.points]
        if n.active and not route.done:
            along, cross = route.locate(s["x"], s["y"])
            m.distance, m.cross_track = math.hypot(along, cross), cross
            m.course_wanted = route.course(s["x"], s["y"])
            m.course = float(getattr(n, "course", 0.0))
            m.speed = float(getattr(n, "speed", 0.0))
            m.predicted = [Point(x=float(x), y=float(y)) for x, y in n.predicted[::4]]
        self.status.publish(m)
        out = Tracks()
        out.header = m.header
        for tr in n.tracker.confirmed():
            d = Track(
                id=tr.id,
                kind=tr.kind,
                x=float(tr.x[0]),
                y=float(tr.x[1]),
                vx=float(tr.x[2]),
                vy=float(tr.x[3]),
                length=float(tr.length),
                beam=float(tr.beam),
                heading=float(tr.heading if tr.heading is not None else math.nan),
                sigma=tr.sigma,
                age=t - tr.born,
                seen=t - tr.seen,
                rule=tr.role or "",
            )
            d.sensors = "+".join(k for k, q in sorted(tr.last.items()) if t - q < 2.0)
            v = (tr.x[2], tr.x[3]) if tr.moving else (0.0, 0.0)
            d.tcpa, near = approach(
                tr.x[0] - s["x"], tr.x[1] - s["y"], v[0] - s["vx"], v[1] - s["vy"]
            )
            d.tcpa, d.cpa = float(d.tcpa), float(max(near - 0.35 * tr.length - 1.0, 0.0))
            out.tracks.append(d)
        self.tracks.publish(out)


def main():
    run(Navigation)
