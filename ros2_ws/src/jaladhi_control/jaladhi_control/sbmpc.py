"""Collision avoidance with COLREG by simulating a small set of behaviours, after Johansen,
Cristofaro and Perez (2016), "Ship collision avoidance using scenario-based model predictive
control".

Every second 13 course offsets (90 degrees to port to 90 degrees to starboard) times 4 speeds
(full, half, stop, astern) are run 60 s ahead against the straight line motion of all other
vessels. Each behaviour gets a cost for nearness, for breaking a rule and for leaving the plan; the
cheapest one is steered. Added here: 12 behaviours that follow the plan up to the next waypoint and
alter course only after it. Without them the vessel would turn away from a free waypoint because of
something that lies on the leg behind it. And, for overtaking a slow vessel, one that goes on
beside the line, parallel to it, and 6 that first go out to 12, 18 or 24 m on either side. With
offsets alone Jaladhi would leave the line farther and farther, come back behind the slow vessel
and begin again.
"""

import math

import numpy as np

from . import colreg
from .frames import wrap

OFFSETS = np.radians(np.arange(-90, 91, 15))  # port is positive
THROTTLE = np.array([1.0, 0.5, 0.0, -0.4])
# rad, offset that stands for "parallel to the leg"; the plan itself has exactly 0 and steers back
# to the line
BESIDE = 1e-4
WIDTHS = np.array([-24.0, -18.0, -12.0, 12.0, 18.0, 24.0])  # m beside the line, port is positive
OWN = 1.0  # half diagonal of the own hulls m
# wanted distance between hulls m
SAFE = {"boat": 14.0, "still": 6.0, "buoy": 4.0, "object": 4.0, "echo": 3.0, "chart": 10.0}


class Obstacle:
    """What the avoidance has to know about one object."""

    def __init__(
        self, x, y, vx=0.0, vy=0.0, length=2.0, beam=2.0, heading=0.0, kind="boat",
        role=colreg.STILL, trust=False, extremis=False, sigma=0.0, sigma_v=0.0, number=0,
    ):
        self.x, self.y, self.vx, self.vy = x, y, vx, vy
        self.length, self.beam, self.heading, self.kind = length, beam, heading, kind
        self.role = role
        self.trust = trust
        self.extremis = extremis
        self.sigma = sigma
        self.sigma_v = sigma_v
        self.number = number

    @property
    def safe(self):
        return (
            SAFE["boat"]
            if self.kind == "boat" and math.hypot(self.vx, self.vy) > 0.45
            else SAFE["still" if self.kind == "boat" else self.kind]
        )


class Avoidance:
    HORIZON, STEP = 60.0, 0.5
    KAPPA = 6.0  # breaking a rule
    KEEP = 5.0  # a stand-on vessel that does not keep course and speed
    TURN = 0.35  # per rad^2 of offset
    # factor for turns to port: when a rule asks for starboard; when either side will do
    # (overtaking, things that lie still)
    PORT, PORT_FREE = 8.0, 1.3
    # factor on the danger of the present behaviour, so that close to another vessel it does not
    # change its mind every second
    HOLD = 0.8
    # per lost part of the speed; it grows by this again for every 25 s of waiting, or 50 s at half
    # speed behind a slow vessel
    SLOW, PATIENCE = 0.9, 25.0
    CHANGE, CHANGE_SPEED = 0.25, 0.3
    OTHER_SIDE = 0.8  # for a change from one side to the other in the middle of an evasion
    # per m that the route is left by more than 20 m, the more the farther off the vessel is
    # already
    AWAY = 0.008
    BACK = 1.25  # factor on the wanted distance for the return to the plan
    SMALL = 0.35  # an alteration under 30 degrees is hard to see for the others (Rule 8b)
    # for going on beside the line, so that the vessel returns to it as soon as it is free
    ASIDE = 0.12
    WIDE = 0.004  # per m of width of an overtaking

    def __init__(self, turn_rate=math.radians(13), lag=1.4, speed_lag=2.0):
        o, p = np.meshgrid(OFFSETS, THROTTLE, indexing="ij")
        later = OFFSETS[np.abs(OFFSETS) > 1e-6]
        self.offset = np.r_[o.ravel(), 0 * later, BESIDE, np.copysign(math.radians(30), WIDTHS)]
        self.throttle = np.r_[p.ravel(), 0 * later + 1, 1.0, 0 * WIDTHS + 1]
        # offset from the next waypoint on
        self.later = np.r_[0 * o.ravel(), later, 0.0, 0 * WIDTHS]
        # distance from the line at which the offset ends
        self.width = np.r_[0 * o.ravel(), 0 * later, 0.0, WIDTHS]
        self.turns = np.abs(self.offset) > 2 * BESIDE
        # only for overtaking; towards the others the alteration stays until they are clear
        self.passing = (self.width != 0) | (self.offset == BESIDE)
        self.turn_rate, self.lag, self.speed_lag = turn_rate, lag, speed_lag
        self.last, self.waited = (0.0, 1.0), 0.0
        self.side = 0.0  # side of the last alteration, kept while going on beside the line
        self.best = int(np.argmin(np.abs(self.offset) + np.abs(self.throttle - 1)))

    def wide(self, cross):
        """Which behaviours are as far beside the line (cross, port is positive) as they want to
        go.
        """
        return (self.width != 0) & (cross * np.sign(self.width) >= np.abs(self.width))

    # Prediction

    def paths(self, own, route, speed, base=None):
        """own: x, y, course, speed; base: course that the offsets are counted from. Returns x, y
        (behaviour, time), courses and the time axis.
        """
        n = round(self.HORIZON / self.STEP)
        m = len(self.offset)
        x, y, c, u = np.full(m, own[0]), np.full(m, own[1]), np.full(m, own[2]), np.full(m, own[3])
        leg = np.full(m, route.leg)
        pts = np.array(route.points, float)
        d = np.diff(pts, axis=0)
        alpha = np.arctan2(d[:, 1], d[:, 0])
        last, base = len(alpha) - 1, route.direction() if base is None else base
        xs, ys, cs = np.empty((m, n)), np.empty((m, n)), np.empty((m, n))
        plan = np.abs(self.offset) < 1e-6
        dt, steep, before = self.STEP, math.tan(route.STEEPEST), np.full(m, np.nan)
        for i in range(n):
            q = np.minimum(leg, last)
            a = alpha[q]
            end = pts[q + 1]
            ca, sa = np.cos(a), np.sin(a)
            along = (end[:, 0] - x) * ca + (end[:, 1] - y) * sa
            cross = (y - end[:, 1]) * ca - (x - end[:, 0]) * sa
            there = (
                (along ** 2 + cross ** 2 < route.REACHED ** 2)
                | (before > 0) & (along <= 0) & (np.abs(cross) < route.PASSED)
            )
            leg = np.where(there & (leg <= last), leg + 1, leg)
            before = np.where(there, np.nan, along)
            ahead = np.minimum(along, np.maximum(route.LOOKAHEAD, np.abs(cross) / steep))
            first = leg == route.leg
            follow = plan & (first | (self.later == 0))
            want = np.where(
                follow,
                a + np.arctan2(-cross, ahead),
                np.where(first, base, a) + self.offset + self.later,
            )
            want = np.where(self.wide(cross), want - self.offset, want)
            goal = speed * self.throttle * (leg <= last)
            goal = np.where(
                follow,
                np.minimum(
                    goal, route.corner(self.turn_rate, np.hypot(ahead, cross), wrap(want - c))
                ),
                goal,
            )
            c = c + np.clip(wrap(want - c) / self.lag, -self.turn_rate, self.turn_rate) * dt
            u = u + (goal - u) * dt / self.speed_lag
            x, y = x + u * np.cos(c) * dt, y + u * np.sin(c) * dt
            xs[:, i], ys[:, i], cs[:, i] = x, y, c
        return xs, ys, cs, dt * np.arange(1, n + 1)

    # Cost

    def hazard(self, ob, own, xs, ys, cs, ts, margin=1.0):
        """Cost of nearness and of broken rules for every behaviour; margin: factor on the wanted
        distance, one per behaviour.
        """
        ox, oy = ob.x + ob.vx * ts, ob.y + ob.vy * ts
        c, s = math.cos(ob.heading), math.sin(ob.heading)
        rx, ry = xs - ox, ys - oy
        ahead, side = rx * c + ry * s, ry * c - rx * s  # own position seen from the other vessel
        half = max(ob.length - ob.beam, 0) / 2
        d = np.hypot(np.maximum(np.abs(ahead) - half, 0), side) - ob.beam / 2 - OWN
        blur = np.minimum(np.sqrt(ob.sigma ** 2 + (ob.sigma_v * ts) ** 2), 6.0)
        d = d - 0.35 * blur
        # how deep and how long inside the other hull: tells bad ways out from worse ones
        touch = np.maximum(1.0 - d, 0.0).sum(1) * self.STEP
        d = np.maximum(d, 0.4)
        safe = np.broadcast_to(ob.safe * np.asarray(margin, float), len(xs))[:, None]
        dv = max(
            1.2, math.hypot(own[3] * math.cos(own[2]) - ob.vx, own[3] * math.sin(own[2]) - ob.vy)
        )
        cost = (np.maximum((safe / d) ** 4 - 1, 0.0) * dv * 0.8 / np.sqrt(ts)).max(1) * (1 + touch)
        safe = safe[:, 0]
        if ob.extremis or ob.role in (colreg.STILL, colreg.FREE):
            return cost
        k = np.argmin(d, 1)
        rows = np.arange(len(k))
        broken = np.zeros(len(k), bool)
        if ob.role == colreg.HEAD_ON:  # pass port to port
            bearing = wrap(np.arctan2(-ry[rows, k], -rx[rows, k]) - cs[rows, k])
            broken = (bearing < 0) & (d[rows, k] < 3 * safe) & (k > 0)
        elif ob.role in (colreg.GIVE_WAY, colreg.OVERTAKING):  # do not cross ahead of the other
            cross = np.diff(np.sign(side), axis=1) != 0
            # what a slow vessel covers in 18 s is less
            reach = (
                min(3.5, 1 + 18 * math.hypot(ob.vx, ob.vy) / ob.safe)
                if ob.role == colreg.GIVE_WAY
                else 2.0
            )
            front = (ahead[:, 1:] > 0) & (ahead[:, 1:] < reach * safe[:, None])
            broken = (cross & front).any(1)
        elif ob.role == colreg.STAND_ON:
            broken = self.turns & (self.offset > 0)
        return cost + self.KAPPA * broken

    def choose(self, own, route, speed, obstacles, base=None):
        """Returns offset (rad), throttle, cost and the predicted path of the best behaviour."""
        xs, ys, cs, ts = self.paths(own, route, speed, base)
        danger = np.zeros(len(self.offset))
        plan = (np.abs(self.offset) < 1e-6) & (self.throttle > 0.99)
        back = (
            plan & (self.last != (0.0, 1.0))
            | (np.abs(self.offset) < 1e-6) & (abs(self.last[0]) > 1e-6)
        )
        # back to the plan, at whatever speed, only when it is clearly free: otherwise it would
        # swing to and fro
        margin = np.where(back, self.BACK, 1.0)
        duty = 0.0
        give = starboard = acting = False
        for ob in obstacles:
            h = self.hazard(ob, own, xs, ys, cs, ts, margin)
            # Rule 17 a i: the other has to keep clear, so the plan counts as safe for now
            if ob.trust:
                h = np.where(plan, 0.0, h)
                if ob.role != colreg.FREE:
                    duty = self.KEEP
            elif ob.role in (colreg.STAND_ON, colreg.OVERTAKEN) or ob.extremis:
                acting = True
            danger = np.maximum(danger, h)
            starboard = starboard or ob.role in (colreg.GIVE_WAY, colreg.HEAD_ON, colreg.STAND_ON)
            give = give or starboard or ob.role == colreg.OVERTAKING
        # at the end of the prediction, and at present
        away, now = route.off(xs[:, -1], ys[:, -1]), float(route.off(own[0], own[1]))
        if acting:  # one vessel that does not keep clear ends the duty to stand on
            duty = 0.0
        o = np.where(self.wide(route.locate(own[0], own[1])[1]), BESIDE, self.offset)
        p = self.throttle
        turns = np.abs(o) > 2 * BESIDE
        same = (np.abs(o - self.last[0]) < 1e-6) & (np.abs(p - self.last[1]) < 1e-6)
        cost = (
            danger * np.where(same, self.HOLD, 1.0)
            + self.TURN * o ** 2 * np.where(o > 0, self.PORT if starboard else self.PORT_FREE, 1.0)
            + self.SLOW * (1 + self.waited / self.PATIENCE) * (1 - p)
            + duty * ((np.abs(o) > 1e-6) | (p < 1))
        )
        cost = (
            cost
            + 0.5 * self.TURN * self.later ** 2 * np.where(self.later > 0, self.PORT_FREE, 1.0)
        )
        cost = (
            cost
            + (
                (
                    self.CHANGE * np.abs(o - self.last[0])
                    + self.CHANGE_SPEED * np.abs(p - self.last[1])
                )
                * ~plan
            )
        )
        cost = (
            cost + self.AWAY * (1 + now / 15.0) * np.maximum(away - 20.0, 0.0)
            + self.OTHER_SIDE * turns * (o * self.side < 0)
        )
        cost = cost + self.ASIDE * (o == BESIDE) + self.WIDE * np.abs(self.width)
        if not any(ob.role == colreg.OVERTAKING for ob in obstacles):
            cost = np.where(self.passing, np.inf, cost)
        if give:
            cost = cost + self.SMALL * (turns & (np.abs(o) < math.radians(29)))
        k = int(np.argmin(cost))
        self.best, self.last = k, (float(o[k]), float(p[k]))
        self.side = math.copysign(1.0, o[k]) if turns[k] else self.side if o[k] == BESIDE else 0.0
        # called once a second
        self.waited = (
            self.waited + min(1.0 - self.last[1], 1.0)
            if self.last[1] < 0.9
            else max(self.waited - 2.0, 0.0)
        )
        return (
            self.last[0], self.last[1], float(cost[k]), np.stack([xs[k], ys[k]], 1),
            float(danger[k]),
        )
