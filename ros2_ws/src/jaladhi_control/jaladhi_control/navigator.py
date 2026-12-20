"""Everything the Jetson decides: tracks, rules, avoidance and steering. Used by navigation_node
and, without ROS, by the Monte Carlo test.
"""

import copy
import math

import numpy as np

from . import colreg
from .frames import wrap
from .guidance import Route
from .sbmpc import Avoidance, Obstacle
from .tracker import Tracker


class Navigator:
    TURN = math.radians(15)  # fastest turn that is asked for
    NEAR = 30.0  # m to a waypoint that something lies on at which it is given up
    TRIES = 3  # so often the vessel goes past a waypoint before it is given up
    SOON = 25.0  # s, a vessel that can not be here earlier does not mind which way Jaladhi turns

    def __init__(self, speed=1.5, chart=()):
        """chart: things known from the sea chart, dicts with x, y, radius (platforms)."""
        self.tracker, self.avoid = Tracker(), Avoidance()
        self.chart, self.cruise = list(chart), speed
        self.route, self.active = Route(), False
        self.own = None
        self.encounters = {}
        self.offset, self.throttle, self.cost, self.danger = 0.0, 1.0, 0.0, 0.0
        self.base = None  # leg and course that the offset is counted from
        self.predicted = np.zeros((0, 2))
        self.next_plan, self.last_t = 0.0, None
        self.leeway = 0.0
        self.level, self.heave = 0.0, 0.0  # mean height and mean square of the heave
        self.situation = "waiting for a route"
        self.skipped = []    # waypoints left out because something lay there
        self.notes = []      # sentences for the log, taken out by navigation_node
        self.enabled = True  # collision avoidance can be switched off for a comparison

    # Inputs

    def odometry(self, t, s):
        """s: state from the autopilot, see Pixhawk.state()."""
        dt = 0.0 if self.own is None else max(0.0, min(0.5, t - self.own["t"]))
        self.own = dict(s, t=t)
        if dt == 0.0:
            self.level = s["z"]
        self.level += dt / 60.0 * (s["z"] - self.level)
        self.heave += dt / 40.0 * ((s["z"] - self.level) ** 2 - self.heave)
        self.tracker.swell(math.sqrt(max(self.heave, 0)))
        self.tracker.level, self.tracker.ego = self.level, (s["vx"], s["vy"])
        u = math.hypot(s["vx"], s["vy"])
        if u > 0.6:
            drift = wrap(math.atan2(s["vy"], s["vx"]) - s["yaw"])
            if abs(drift) < 0.7:
                self.leeway += min(1.0, dt / 4.0) * (drift - self.leeway)

    def send(self, points, speed=0.0):
        """New route, starting at the present position."""
        if not points or self.own is None:
            self.route, self.active = Route(), False
            self.situation = "waiting for a route"
            return False
        self.route = Route(
            points, start=(self.own["x"], self.own["y"]), speed=speed or self.cruise
        )
        self.active, self.offset, self.throttle, self.base, self.skipped = True, 0.0, 1.0, None, []
        self.avoid.last = (0.0, 1.0)
        return True

    # Decisions

    def _obstacles(self, t):
        s = self.own
        course = self.route.course(s["x"], s["y"])
        me, leg = (s["x"], s["y"], course, self.route.speed), self.route.bearing(s["x"], s["y"])
        steady = (
            abs(
                wrap(
                    course - (
                        math.atan2(s["vy"], s["vx"])
                        if math.hypot(s["vx"], s["vy"]) > 0.5
                        else s["yaw"]
                    )
                )
            )
            < 0.3
        )
        out, seen = [], set()
        for tr in self.tracker.confirmed():
            seen.add(tr.id)
            tr_t = max(0.0, min(2.0, t - tr.t))
            x, y = tr.x[0] + tr.x[2] * tr_t, tr.x[1] + tr.x[3] * tr_t
            v = tr.speed if tr.moving else 0.0
            bow = tr.heading
            c = math.atan2(tr.x[3], tr.x[2]) if v else (bow or 0.0)
            # no boat sails sideways: then the bow was seen wrong
            if bow is None or v and abs(wrap(bow - c)) > math.pi / 3:
                bow = c
            # a new number for a vessel that was already there keeps its rule
            if tr.id not in self.encounters:
                old = min(
                    (
                        q
                        for q in self.tracker.confirmed()
                        if q.id in self.encounters and q.kind == tr.kind != "buoy"
                    ),
                    key=lambda q: math.hypot(q.x[0] - x, q.x[1] - y),
                    default=None,
                )
                near = (
                    old is not None
                    and (
                        math.hypot(old.x[0] - x, old.x[1] - y)
                        < 0.5 * (old.length + tr.length) + 3.0
                    )
                )
                self.encounters[tr.id] = (
                    copy.copy(self.encounters[old.id])
                    if near
                    else colreg.Encounter()
                )
            e = self.encounters[tr.id]
            s_v = math.sqrt((tr.p[2, 2] + tr.p[3, 3]) / 2)
            r = max(math.hypot(x - s["x"], y - s["y"]), 0.1)
            u = np.array([(x - s["x"]) / r, (y - s["y"]) / r])
            blur = math.sqrt(u @ tr.p[:2, :2] @ u), math.sqrt(u @ tr.p[2:4, 2:4] @ u)
            role = e.update(
                t, me, (x, y, c, v), 0.35 * tr.length + 1.0, settled=v > 2.5 * s_v, steady=steady,
                blur=blur, leg=leg,
            )
            tr.role = role
            out.append(
                Obstacle(
                    x,
                    y,
                    tr.x[2] if v else 0.0,
                    tr.x[3] if v else 0.0,
                    tr.length,
                    tr.beam,
                    bow,
                    tr.kind,
                    role,
                    e.trust,
                    e.extremis,
                    tr.sigma,
                    s_v if tr.kind != "buoy" else 0.0,
                    tr.id,
                )
            )
        for i in [i for i in self.encounters if i not in seen]:
            del self.encounters[i]
        # near field: the hull is where the LiDAR sees it, whatever the filter believes
        for when, x, y, width, vx, vy in self.tracker.echoes:
            if t - when < 0.5:
                out.append(
                    Obstacle(
                        x + vx * (t - when), y + vy * (t - when), vx, vy, width, width, kind="echo"
                    )
                )
        for q in self.chart:
            out.append(
                Obstacle(
                    q["x"], q["y"], length=2 * q["radius"], beam=2 * q["radius"], kind="chart"
                )
            )
        return out

    def plan(self, t):
        """Once a second: which behaviour."""
        s = self.own
        speed = math.hypot(s["vx"], s["vy"])
        obstacles = self._obstacles(t)
        near = [o for o in obstacles if math.hypot(o.x - s["x"], o.y - s["y"]) < 160 + o.length]
        if not self.enabled:
            near = []
        elif self._blocked(near) and self.route.done:
            return
        u = s["vx"] * math.cos(s["yaw"]) + s["vy"] * math.sin(s["yaw"])
        # going astern the bow points away from the motion: speed below zero, course still where
        # the bow is
        way = math.copysign(1.0, u)
        course = math.atan2(way * s["vy"], way * s["vx"]) if speed > 0.5 else s["yaw"]

        # The base stays the same during an evasion. But past the waypoint every offset from the
        # leg would lead away from it, so there the way back counts, unless a vessel nearby is owed
        # a steady course
        def soon(o):
            return math.hypot(o.x - s["x"], o.y - s["y"]) < self.SOON * (
                self.route.speed + math.hypot(o.vx, o.vy)
            )

        back = self.route.locate(s["x"], s["y"])[0] < 0 and not any(
            o.role not in (colreg.FREE, colreg.STILL) and soon(o) for o in near
        )
        if self.base is None or self.base[0] != self.route.leg or abs(self.offset) < 1e-6 or back:
            self.base = self.route.leg, self.route.bearing(s["x"], s["y"])
        self.offset, self.throttle, self.cost, self.predicted, self.danger = self.avoid.choose(
            (s["x"], s["y"], course, u), self.route, self.route.speed, near, self.base[1]
        )
        active = [o for o in near if o.role != colreg.FREE and o.kind != "echo"]
        if active:
            order = {
                colreg.GIVE_WAY: 0, colreg.HEAD_ON: 0, colreg.OVERTAKING: 1, colreg.STAND_ON: 1,
                colreg.OVERTAKEN: 2, colreg.STILL: 3,
            }
            o = min(active, key=lambda q: (order[q.role], math.hypot(q.x - s["x"], q.y - s["y"])))
            text = colreg.TEXT[o.role]
            if o.role in (colreg.STAND_ON, colreg.OVERTAKEN) and not o.trust:
                text = "Rules 17a(ii) and 17b: the other vessel does not give way, turning away"
            self.situation = (
                text
                if o.role != colreg.STILL or abs(self.offset) > 1e-6
                else "following the route"
            )
        else:
            self.situation = "following the route"

    def _blocked(self, near):
        """Leaves out a waypoint that something lies on, and one that the vessel went past again
        and again without getting there. Returns whether it did.
        """
        x, y = self.route.points[self.route.leg + 1]
        still = [
            o
            for o in near
            if (
                o.kind != "echo"
                and o.role in (colreg.STILL, colreg.FREE)
                and math.hypot(o.vx, o.vy) < 0.1
                and o.sigma < 4.0
            )
        ]
        room = min(
            (math.hypot(o.x - x, o.y - y) - o.safe - o.length / 2 for o in still), default=math.inf
        )
        # nothing comes after the last one, so it is tried once in any case
        if self.route.leg == len(self.route.points) - 2:
            taken = room < -1.5 and self.route.missed > 0
        else:
            taken = room < 0 and math.hypot(x - self.own["x"], y - self.own["y"]) < self.NEAR
        if not taken and self.route.missed < self.TRIES:
            return False
        self.skipped.append((x, y))
        self.notes.append(
            f"waypoint {self.route.leg + 1} skipped: " + (
                "something lies there" if taken else f"blocked {self.route.missed} times"
            )
        )
        self.route.skip()
        return True

    def _finish(self):
        self.active, n = False, len(self.skipped)
        self.situation = "route finished" + (
            f", {n} waypoint{'s' * (n > 1)} skipped" if n else ""
        )

    def step(self, t):
        """Ten times a second. Returns turn rate (rad/s), speed and sideways speed (m/s), or None
        when there is nothing to do.
        """
        if self.own is None or not self.active:
            return None
        s = self.own
        done = self.route.update(s["x"], s["y"])
        if not done and t >= self.next_plan:
            self.next_plan = t + 1.0
            self.plan(t)
            done = self.route.done
        if done:
            self._finish()
            return None
        straight = abs(self.offset) < 1e-6
        way, distance = self.route.aim(s["x"], s["y"])
        self.course = (
            way
            if straight
            else wrap(
                (self.base[1] if self.base[0] == self.route.leg else self.route.direction())
                + self.offset
            )
        )
        self.speed = self.route.speed * self.throttle
        lee = self.leeway if self.speed > 0.5 else 0.0
        e = wrap(self.course - lee - s["yaw"])
        rate = max(-self.TURN, min(self.TURN, 0.7 * e))
        # slow down for a sharp corner, otherwise the turn swings wide
        speed = self.speed * (1.0 if abs(e) < 0.9 or self.speed < 0 else 0.6)
        if straight:
            speed = min(speed, float(self.route.corner(self.TURN, distance, e)))
        return rate, speed, 0.0
