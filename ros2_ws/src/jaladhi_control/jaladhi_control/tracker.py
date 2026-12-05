"""Follows boats and buoys: an extended Kalman filter per object that joins the cameras (far field)
and the LiDAR (near field).

State: x, y, vx, vy in the local frame, logarithm of the width across the line of sight, height of
the water at that place. A camera gives azimuth, angle of the water line below the horizon and
width in the picture; the LiDAR gives the nearest point of the hull. From a camera 0.9 m above a
sea with waves the water line alone says little about a boat 60 m away, and the error stays the
same for a second or more, as the wave does. The width does not mind the waves: a box that grows by
5 % in a second belongs to something that is there in 20 s, whatever its distance. The bow that
YOLO finds (class head) tells which way a boat points long before its motion does; this is the idea
of the paper, used here for the filter.
"""

import math

import numpy as np
from scipy.optimize import linear_sum_assignment

from .frames import wrap
from .vision import FOCAL, HALF_FOV

LENGTH = {"boat": 9.0, "buoy": 1.8, "object": 2.0}
# across the line of sight m, and the scatter of its logarithm
WIDTH = {"boat": (7.0, 0.7), "buoy": (1.9, 0.35), "object": (2.0, 0.7)}
SLENDER = 3.3  # length over beam of a small boat
# m/s, scatter of the velocity of a boat along each axis before anything has been seen of it
USUAL_SPEED = 2.4
WOBBLE = math.radians(3.0)  # rad per root second, how fast the heading of a boat wanders
SWELL_TIME = 1.2  # s, how long the water at one place keeps its height
GATE = 13.0
NARROWEST = 0.4  # m, no vessel or buoy is less wide than this


class Track:
    def __init__(self, number, t, kind, x, p):
        self.id, self.t, self.born, self.seen = number, t, t, t
        self.x, self.p = np.zeros(6), np.zeros((6, 6))
        self.x[:4], self.p[:4, :4] = x, p
        self.x[4], self.p[4, 4] = math.log(WIDTH[kind][0]), WIDTH[kind][1] ** 2
        self.sight = None  # azimuth of the last picture
        self.whole = t  # time of the last picture that showed both sides of the hull
        # side -> time, azimuth, depression and half width of a box whose other side was cut off
        self.edge = {}
        self.half = False  # begun from a box that was cut off, and not seen whole since
        self.votes = {kind: 1.0}
        self.length, self.doubt = LENGTH[kind], 0.5  # m, and the scatter of its logarithm
        self.hits, self.tries, self.confirmed = 1, 1, False
        self.missed = 0         # pictures in a row in which it should have been seen
        self.bow = np.zeros(2)  # sum of unit vectors from the bow in the pictures
        self.last = {}          # sensor -> time
        self.role = None
        self.moving = False
        # how badly the azimuths of late fit a straight course: squared error over the expected
        # one, smoothed
        self.strain = 0.0

    @property
    def kind(self):
        v = {k: q for k, q in self.votes.items() if k != "object"}
        return max(v, key=v.get) if v else "object"

    @property
    def beam(self):
        return self.length if self.kind != "boat" else max(1.0, self.length / SLENDER)

    @property
    def speed(self):
        return float(math.hypot(self.x[2], self.x[3]))

    @property
    def sigma(self):
        return float(math.sqrt(max(np.linalg.eigvalsh(self.p[:2, :2])[1], 0)))

    def pointing(self):
        """Heading and its scatter (rad), from the motion when that stands out from its uncertainty
        and from the bow in the pictures; None when neither helps.
        """
        s = max(0.15, math.sqrt((self.p[2, 2] + self.p[3, 3]) / 2))
        ratio = self.speed / s
        v = 4 * self.bow + (
            self.x[2:4] / self.speed * min(ratio, 6.0) ** 2
            if ratio > 2.2 and self.speed > 0.4
            else 0
        )
        n = float(np.hypot(*v))
        return (math.atan2(v[1], v[0]), 1 / math.sqrt(n)) if n > 3.0 else None

    @property
    def heading(self):
        q = self.pointing()
        return q[0] if q else None

    def judge(self):
        """Under way or not: a speed that stands out from its own uncertainty, and stays under way
        until it has clearly stopped. Not knowing is not having stopped.
        """
        s = math.sqrt((self.p[2, 2] + self.p[3, 3]) / 2)
        v = self.speed
        self.moving = self.kind != "buoy" and (
            v > 0.3 and v > min(s, 0.45) if self.moving else v > 0.45 and v > 2.2 * s
        )

    def reach(self, azimuth):
        """How much nearer than the middle the nearest point of the hull is, seen from far along a
        line of sight; hull taken as an ellipse.
        """
        a, b = self.length / 2, self.beam / 2
        h = self.heading
        if h is None or self.kind != "boat":
            return 0.7 * self.length / 2 if self.kind == "boat" else a
        return math.hypot(a * math.cos(h - azimuth), b * math.sin(h - azimuth))

    def across(self, azimuth):
        """Width of the hull as seen along a line of sight."""
        h = self.heading
        if self.kind != "boat":
            return self.length
        if h is None:
            return 0.7 * self.length
        return math.hypot(self.length * math.sin(h - azimuth), self.beam * math.cos(h - azimuth))

    def radius(self, azimuth):
        """From the middle to the side of the hull in one direction."""
        a, b = self.length / 2, self.beam / 2
        h = self.heading
        if h is None or self.kind != "boat":
            return 0.7 * self.length / 2 if self.kind == "boat" else a
        return a * b / math.hypot(b * math.cos(h - azimuth), a * math.sin(h - azimuth))

    def growth(self):
        """How fast the width across the line of sight may change by itself, as scatter of its
        logarithm per root second. A boat seen end on grows wider with every degree that it turns.
        Without this the filter would take a boat that turns away for one that comes nearer fast.
        """
        if self.kind == "buoy":
            return 0.005
        q = self.pointing()
        if q is None or self.sight is None:
            return math.hypot(0.02, 0.6 * WOBBLE)
        a = q[0] - self.sight
        s, c = math.hypot(math.sin(a), 0.7 * min(q[1], 0.5)), abs(math.cos(a))
        return math.hypot(
            0.02, WOBBLE * (1 - 1 / SLENDER ** 2) * s * c / (s * s + (c / SLENDER) ** 2)
        )

    def unrest(self):
        """How much more than usual the motion may change, as a factor. The azimuth is what a
        camera measures best: when it leaves the straight course, the boat is turning.
        """
        return 1.0 if self.kind == "buoy" else min(max(5 * self.strain, 1.0), 10.0)

    def predict(self, t, wave):
        dt = t - self.t
        if dt <= 0:
            return
        f = np.eye(6)
        f[0, 2] = f[1, 3] = dt
        f[5, 5] = math.exp(-dt / SWELL_TIME)
        # m/s2, how hard such a thing speeds up or turns
        q = 0.01 if self.kind == "buoy" else 0.16 * self.unrest()
        g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = f @ self.x
        self.p = f @ self.p @ f.T
        self.p[:4, :4] += q * q * (g @ g.T) * max(1.0, 1.0 / max(dt, 0.05)) * 0.5
        self.p[4, 4] += (self.growth() * self.unrest()) ** 2 * dt
        self.p[5, 5] += wave ** 2 * (1 - f[5, 5] ** 2)
        self.t = t

    def turned(self, azimuth):
        """A boat that is seen from another side has another width."""
        if self.sight is not None and self.kind == "boat":
            d = abs(wrap(azimuth - self.sight))
            if self.heading is None:
                self.p[4, 4] += (2.0 * d) ** 2
            else:
                change = math.log(self.across(azimuth) / self.across(self.sight))
                self.x[4] += change
                self.p[4, 4] += (0.5 * change) ** 2 + (0.5 * d) ** 2
        self.sight = azimuth

    def correct(self, innovation, h, r):
        s = h @ self.p @ h.T + r
        k = np.linalg.solve(s, h @ self.p).T
        self.x = self.x + k @ innovation
        m = np.eye(6) - k @ h
        self.p = m @ self.p @ m.T + k @ r @ k.T

    def keel(self):
        """A boat hardly moves sideways, and the bow in the pictures shows which way that is. Used
        only down to the certainty that this direction really has: its errors do not average out,
        and counted again with every picture they would hold down the speed ahead as well.
        """
        if np.hypot(*self.bow) < 1.5:
            return
        h = math.atan2(self.bow[1], self.bow[0])
        n = np.array([-math.sin(h), math.cos(h)])
        now = float(n @ self.p[2:4, 2:4] @ n)
        least = (
            0.3 + 0.3 * math.hypot(self.speed, math.sqrt((self.p[2, 2] + self.p[3, 3]) / 2))
        ) ** 2
        if now > least:
            then = max(least, 0.85 * now)
            self.correct(
                np.array([-(n @ self.x[2:4])]),
                np.array([[0, 0, n[0], n[1], 0, 0]]),
                np.array([[now * then / (now - then)]]),
            )

    def vote(self, kind, weight):
        before = self.kind
        for k in self.votes:
            self.votes[k] *= 0.98
        self.votes[kind] = self.votes.get(kind, 0) + weight
        if before == "buoy" and self.kind == "boat":  # no buoy after all: it may be under way
            self.p[2, 2] += 1.5 ** 2
            self.p[3, 3] += 1.5 ** 2
            self.p[4, 4] += 0.3 ** 2

    def strange(self, kind):
        """How badly a picture of another class fits, on the scale of a squared distance."""
        mine = self.kind
        return (
            0.0
            if mine in (kind, "object")
            else min(10.0, 2.5 + max(self.votes[mine] - self.votes.get(kind, 0), 0))
        )


class Tracker:
    def __init__(self):
        self.tracks, self.count = [], 0
        # camera -> time and azimuth of its axis; own position
        self.views, self.place = {}, (0.0, 0.0)
        self.ego = (0.0, 0.0)  # own velocity over ground
        # height of the mean water in the local frame: the tide, and the slow error of the GNSS
        self.level = 0.0
        self.echoes = []
        self.wave = 0.12  # m, how much the water line of others goes up and down

    def swell(self, heave_rms):
        """The own heave tells how high the sea is."""
        self.wave = float(np.hypot(0.06, 1.2 * heave_rms))

    # Camera

    def _polar(self, tr, eye):
        """What the picture should show: azimuth, logarithms of the tangents of the angle of the
        water line below the horizon and of the width; and their derivatives.
        """
        dx, dy = tr.x[0] - eye[0], tr.x[1] - eye[1]
        r = max(math.hypot(dx, dy), 0.5)
        az = math.atan2(dy, dx)
        near = max(r - tr.reach(az), 0.1 * r, 1.0)
        up = max(eye[2] - tr.x[5], 0.15)  # camera above the water at that place
        h = np.zeros((3, 6))
        h[0, 0], h[0, 1] = -dy / r ** 2, dx / r ** 2
        h[1, 0], h[1, 1], h[1, 5] = -dx / r / near, -dy / r / near, -1 / up
        h[2, 0], h[2, 1], h[2, 4] = -dx / r ** 2, -dy / r ** 2, 1.0
        return np.array([az, math.log(up / near), tr.x[4] - math.log(r)]), near, r, h

    def _to_polar(self, x, eye):
        """Modified polar coordinates: logarithm of the distance, azimuth, and the relative
        velocity divided by the distance. A camera measures in these terms: its errors are a part
        of the distance, not metres, and in x and y a filter would believe the short distances too
        easily.
        """
        dx, dy, wx, wy = x[0] - eye[0], x[1] - eye[1], x[2] - self.ego[0], x[3] - self.ego[1]
        r = max(math.hypot(dx, dy), 0.5)
        u, n = np.array([dx, dy]) / r, np.array([-dy, dx]) / r
        a, b = (wx * u[0] + wy * u[1]) / r, (wx * n[0] + wy * n[1]) / r
        f = np.eye(6)
        f[0, :2], f[1, :2] = u / r, n / r
        f[2, :2], f[3, :2] = (b * n - a * u) / r, (-a * n - b * u) / r
        f[2, 2:4], f[3, 2:4] = u / r, n / r
        return np.array([math.log(r), math.atan2(dy, dx), a, b, x[4], x[5]]), f

    def _from_polar(self, y, eye):
        r, c, s = math.exp(min(y[0], 6.5)), math.cos(y[1]), math.sin(y[1])
        u, n, a, b = np.array([c, s]), np.array([-s, c]), y[2], y[3]
        w = r * (a * u + b * n)
        g = np.eye(6)
        g[:2, 0], g[:2, 1] = r * u, r * n
        g[2:4, 0], g[2:4, 1], g[2:4, 2], g[2:4, 3] = w, r * (a * n - b * u), r * u, r * n
        return (
            np.array(
                [
                    eye[0] + r * c, eye[1] + r * s, self.ego[0] + w[0], self.ego[1] + w[1], y[4],
                    y[5],
                ]
            ),
            g,
        )

    def _measured(self, tr, o, eye, az, near, r):
        """The same three values from the box, with their noise. The third one is missing when part
        of the hull is outside the picture.
        """
        middle, s_az = o["azimuth"], math.hypot(0.007, 0.12 * o["half_width"])
        down = max(o["depression"], 0.0015)
        # rough: no horizon in the picture, only the attitude
        s_down = math.hypot(
            (2.5 if o.get("rough") else 1.7) / FOCAL / max(eye[2] / near, down), 0.05
        )
        if o["cut_left"] or o["cut_right"] or "strip" in o:
            s_down = math.hypot(
                self._strip(o.get("strip", o["half_width"])) / math.sqrt(eye[2] / near * down),
                0.05,
            )
        if o["cut_left"] or o["cut_right"]:
            if o["cut_left"] and o["cut_right"]:
                middle, s_az = az, 0.5
            else:  # count from the side that is still visible
                half = math.atan(tr.across(az) / 2 / r)
                middle = (
                    o["azimuth"] - o["half_width"] + half
                    if o["cut_left"]
                    else o["azimuth"] + o["half_width"] - half
                )
                s_az = math.hypot(0.01, 0.3 * half)
            # the nearest part of the hull may be the one that is not in the picture
            s_down = math.hypot(s_down, 0.3)
            return np.array([middle, math.log(math.tan(down))]), np.diag([s_az ** 2, s_down ** 2])
        s_width = math.hypot(0.03 + 0.1 * o["half_width"], 1.3 / FOCAL / o["half_width"])
        return (
            np.array(
                [
                    middle,
                    math.log(math.tan(down)),
                    math.log(2 * math.tan(min(o["half_width"], 1.2))),
                ]
            ),
            np.diag([s_az ** 2, s_down ** 2, s_width ** 2]),
        )

    @staticmethod
    def _strip(half_width):
        """Error of the water line (rad) of a hull that the border of the picture cuts off.
        Measured in Gazebo: 1.4 px for a strip of 100 px, 3.2 px for one of 20 px. It lasts for
        about a second, so pictures in a row are no new evidence; twice the error makes up for
        that.
        """
        return 2 * (0.9 + 45 / max(2 * FOCAL * half_width, 10)) / FOCAL

    @staticmethod
    def _join(tr, o, t):
        """A hull on the seam of two cameras is cut off in both pictures. Its left edge from the
        one and its right edge from the other make a whole box. Returns the edges and the box.
        """
        if o["cut_left"] == o["cut_right"]:
            return tr.edge, o
        side, across = ("left", "right") if o["cut_right"] else ("right", "left")
        edge = {
            **tr.edge,
            side: (
                t,
                o["azimuth"] + (o["half_width"] if side == "left" else -o["half_width"]),
                o["depression"],
                o["half_width"],
            ),
        }
        if across not in edge or t - edge[across][0] > 0.6:
            return edge, o
        left, right = edge["left"], edge["right"]
        half = wrap(left[1] - right[1]) / 2
        if not o["half_width"] < half < 1.2:
            return edge, o
        wide, narrow = sorted((left, right), key=lambda q: -q[3])
        # the nearest part of the hull may be in either picture, but a narrow strip tells little
        down = max(wide[2], narrow[2]) if narrow[3] > 0.07 else wide[2]
        return (
            edge,
            dict(
                o, azimuth=wrap(right[1] + half), half_width=half, depression=down, cut_left=False,
                cut_right=False, bow_seen=False, strip=wide[3],
            ),
        )

    @classmethod
    def _joined(cls, tr, o, t):
        """The same for a box that belongs to this track: its edge is kept for the next picture."""
        tr.edge, o = cls._join(tr, o, t)
        return o

    @staticmethod
    def _meets(tr, o, t):
        """Is this box the other half of a hull that this track had at the same seam a moment ago?
        Then both boxes end at the seam and are about as far off.
        """
        if o["cut_left"] == o["cut_right"]:
            return False
        across, s = ("right", 1) if o["cut_right"] else ("left", -1)
        seen, azimuth, down, half = tr.edge.get(across, (-1e9, 0, 0, 0))
        gap = wrap(o["azimuth"] - s * o["half_width"] - azimuth - s * 2 * half)
        return (
            t - seen < 0.6
            and abs(gap) < 0.15
            and (
                abs(o["depression"] - down) < 0.012
                or 0.37 < max(o["depression"], 0.001) / max(down, 0.001) < 2.7
            )
        )

    @staticmethod
    def _differ(z, want):
        e = z - want[: len(z)]
        e[0] = wrap(e[0])
        return e

    def camera(self, t, name, objects, eye, forward):
        """objects: from vision.objects(); eye: x, y, height of the camera; forward: azimuth of its
        axis.
        """
        self._to(t)
        eye = (eye[0], eye[1], max(eye[2] - self.level, 0.3))
        self.views[name], self.place = (t, forward), (eye[0], eye[1])
        objects = [o for o in objects if o["half_width"] > 0]
        # the first guess from one half of a hull may be far out, so with the other half the track
        # begins anew
        for o in objects:
            for i, tr in enumerate(self.tracks):
                if tr.half and self._meets(tr, o, t):
                    edge, whole = self._join(tr, o, t)
                    if whole is not o and self._start_from_camera(whole, eye, t):
                        new = self.tracks.pop()
                        new.id = tr.id
                        new.born = tr.born
                        new.hits = tr.hits
                        new.tries = tr.tries
                        new.confirmed = tr.confirmed
                        new.votes = tr.votes
                        new.edge = edge
                        new.last = tr.last
                        self.tracks[i] = new
                        break
        cost = np.full((len(self.tracks), len(objects)), 1e6)
        for i, tr in enumerate(self.tracks):
            want, near, r, h = self._polar(tr, eye)
            for j, alone in enumerate(objects):
                whole = self._join(tr, alone, t)[1]
                # a part of a hull may fit only together with the part in the picture beside it
                for o in (alone,) if whole is alone else (alone, whole):
                    z, noise = self._measured(tr, o, eye, want[0], near, r)
                    n = len(z)
                    e, s = self._differ(z, want), h[:n] @ tr.p @ h[:n].T + noise
                    if n == 3:
                        s[2, 2] += 0.25 ** 2  # may show another side since the last picture
                    d = float(e @ np.linalg.solve(s, e)) + tr.strange(o["kind"])
                    if d < GATE and abs(e[0]) < max(
                        0.12, 1.2 * o["half_width"], 3 * math.sqrt(s[0, 0])
                    ):
                        cost[i, j] = min(cost[i, j], d + math.log(np.linalg.det(s[:2, :2]) * 1e6))
        cost -= 100  # finite values must beat "no partner"
        used = set()
        for i, j in zip(*linear_sum_assignment(cost)) if cost.size else ():
            if cost[i, j] > 1e5:
                continue
            used.add(j)
            self._camera_update(
                self.tracks[i], self._joined(self.tracks[i], objects[j], t), eye, t
            )
        # what is left may still belong to a boat that turned out to be farther off than its filter
        # believes
        for j, o in enumerate(objects):
            if j in used or o["kind"] != "boat":
                continue
            for tr in self.tracks:
                if tr.seen == t or tr.kind != "boat" or not tr.confirmed:
                    continue
                want, near, r, _ = self._polar(tr, eye)
                far = eye[2] / math.tan(max(o["depression"], 0.004))
                if (
                    abs(wrap(o["azimuth"] - want[0]))
                    < o["half_width"] + math.atan(tr.across(want[0]) / 2 / r)
                    and 0.45 < far / near < 2.2
                ):
                    tr.p[:4, :4] *= 4.0
                    tr.p[4, 4] += 0.2 ** 2
                    self._camera_update(tr, self._joined(tr, o, t), eye, t)
                    used.add(j)
                    break
        for tr in self.tracks:
            want, _, r, h = self._polar(tr, eye)
            if abs(wrap(want[0] - forward)) < HALF_FOV - 0.05 and r < 120:
                tr.tries += 1
                # hidden, or taken for that one
                behind = any(
                    abs(wrap(o["azimuth"] - want[0])) < o["half_width"] + 0.02 for o in objects
                )
                if (
                    tr.seen < t
                    and not behind
                    and r < 11 * tr.length
                    and h[0] @ tr.p @ h[0] < 0.15 ** 2
                ):
                    tr.missed += 1
        for j, o in enumerate(objects):
            if (
                j not in used
                and o["score"] > 0.4
                and not any(self._meets(tr, o, t) for tr in self.tracks)
            ):
                self._start_from_camera(o, eye, t)
        self._tidy(t)

    def _camera_update(self, tr, o, eye, t):
        tr.turned(o["azimuth"])
        want, near, r, h = self._polar(tr, eye)
        z, noise = self._measured(tr, o, eye, want[0], near, r)
        # a boat goes on turning while a part of it is out of sight, so the width may be quite
        # another one by then
        if len(z) == 3:
            tr.p[4, 4] += (0.06 * max(t - tr.whole - 1.0, 0.0)) ** 2 if tr.kind == "boat" else 0.0
            tr.whole, tr.half = t, False
        if len(z) == 3 and abs(z[2] - want[2]) > max(
            3.5 * math.sqrt(h[2] @ tr.p @ h[2] + noise[2, 2]), 0.25
        ):
            # half hidden, or it shows another side: no news about the distance
            tr.p[4, 4] += 0.3 ** 2
            z, noise = z[:2], noise[:2, :2]
        n = len(z)
        tr.strain += 0.25 * (
            min(wrap(z[0] - want[0]) ** 2 / (h[0] @ tr.p @ h[0] + noise[0, 0]), 30.0) - tr.strain
        )
        y, f = self._to_polar(tr.x, eye)
        y0, p0 = y.copy(), f @ tr.p @ f.T
        for _ in range(3):
            tr.x, g = self._from_polar(y, eye)
            want, _, _, h = self._polar(tr, eye)
            h = h[:n] @ g
            e = self._differ(z, want) - h @ (y0 - y)
            k = np.linalg.solve(h @ p0 @ h.T + noise, h @ p0).T
            y = y0 + k @ e
        m = np.eye(6) - k @ h
        p = m @ p0 @ m.T + k @ noise @ k.T
        if tr.kind == "boat":
            self._keep_prior(y, p, math.exp(y0[0]))
        tr.x, g = self._from_polar(y, eye)
        tr.p = g @ p @ g.T
        want, _, r, _ = self._polar(tr, eye)
        tr.vote(o["kind"], o["score"])
        self._shape(tr, o, want[0], r)
        self._hit(tr, t, "kamera")

    def _keep_prior(self, y, p, before):
        """What is known of the speed beforehand is in m/s, but the camera measures speed over
        distance. When the distance is put right, the share of the prior has to be converted anew.
        Otherwise a boat first guessed too far off leaves a false certainty that it hardly moves.
        before: distance until now.
        """
        now, c, s = math.exp(y[0]), math.cos(y[1]), math.sin(y[1])
        # weight of the prior: one over its variance
        old, new = (before / USUAL_SPEED) ** 2, (now / USUAL_SPEED) ** 2
        for i, own in (
            (2, self.ego[0] * c + self.ego[1] * s), (3, self.ego[1] * c - self.ego[0] * s)
        ):
            total = 1 / p[i, i]
            seen = max(total - old, 0.0)  # what the pictures have told
            f = total / (seen + new)
            y[i] = f * y[i] + (min(old, total) * own / before - new * own / now) / (seen + new)
            p[i, :] *= math.sqrt(f)
            p[:, i] *= math.sqrt(f)

    def _shape(self, tr, o, az, r):
        """Length from the width in the picture, direction from the place of the bow in the box."""
        cut = o["cut_left"] or o["cut_right"]
        size = 2 * r * math.tan(min(o["half_width"], 1.2))
        if o["kind"] == "buoy":
            if not cut:
                tr.length += 0.1 * (float(np.clip(size, 0.8, 4.0)) - tr.length)
            return
        if o["bow_seen"] and not cut:
            f = o["bow_offset"]
            turn = math.atan2(abs(f) / SLENDER, max(0.8 - abs(f), 0.02))
            # The place in the box shows how far the boat points to our right or left, but not
            # whether it comes or goes: a high stem is seen from the quarter, too. The motion
            # decides on that. In doubt the boat comes, the more so the nearer its bow is to the
            # middle; from right astern the bow is hardly ever found.
            u = np.array([math.cos(az), math.sin(az)])
            goes = u @ tr.x[2:4] > (1.2 - 0.8 * math.sin(turn)) * math.sqrt(u @ tr.p[2:4, 2:4] @ u)
            h = az - math.copysign(turn, f) if goes else az + math.pi + math.copysign(turn, f)
            tr.bow = 0.85 * tr.bow + 0.45 * np.array([math.cos(h), math.sin(h)])
            tr.keel()
        else:
            tr.bow *= 0.97
        if cut:  # only a lower limit
            if size > tr.length * 1.2:
                tr.length += 0.05 * (min(size, 30.0) - tr.length)
            return
        q = tr.pointing()
        if q is None:
            width, scatter = 0.7, 0.4  # mean over all directions
        else:
            c, s = abs(math.cos(q[0] - az)), abs(math.sin(q[0] - az))
            width = math.hypot(s, c / SLENDER)
            scatter = math.hypot(0.15, min(s * c / width ** 2 * q[1], 0.6))
        scatter = math.hypot(scatter, min(tr.sigma / r, 0.5))
        # the errors of pictures in a row are alike, so each one counts little
        gain = tr.doubt ** 2 / (tr.doubt ** 2 + 8 * scatter ** 2)
        tr.length = float(
            np.clip(
                tr.length * math.exp(gain * math.log(max(size, 0.5) / width / tr.length)),
                2.5,
                30.0,
            )
        )
        tr.doubt = max(tr.doubt * math.sqrt(1 - gain), 0.08)

    def _start_from_camera(self, o, eye, t):
        """First guess of the distance: from the water line and from the usual size of such a
        thing, each with its own doubt. Returns whether a track was begun.
        """
        kind = o["kind"]
        r = np.geomspace(3.0, 300.0, 120)
        near = np.maximum(r - 0.3 * LENGTH[kind], 1.0)
        cut = o["cut_left"] or o["cut_right"]
        s_down = np.sqrt(
            (
                self._strip(o.get("strip", o["half_width"]))
                if cut or "strip" in o
                else 1.7 / FOCAL
            ) ** 2
            + (self.wave / near) ** 2 + (0.3 * o["depression"] if cut else 0.0) ** 2
        )
        low = ((o["depression"] - np.arctan2(eye[2], near)) / s_down) ** 2
        q = np.log(r) - np.log(s_down) - 0.5 * low
        angle = math.log(2 * math.tan(min(o["half_width"], 1.2)))
        if not cut and low[angle + np.log(r) > math.log(NARROWEST)].min(initial=99.0) > 9.0:
            return False  # so low in the picture and so narrow: foam or a glint nearby
        self.count += 1
        tr = Track(self.count, t, kind, [0, 0, 0, 0], np.zeros((4, 4)))
        if not cut:
            q -= 0.5 * ((angle + np.log(r) - tr.x[4]) / WIDTH[kind][1]) ** 2
        q = np.exp(q - q.max())
        q /= q.sum()
        far = float(q @ r)
        s_r = max(math.sqrt(float(q @ (r - far) ** 2)), 0.05 * far + 0.2 * LENGTH[kind])
        z, noise = self._measured(
            tr, o, eye, o["azimuth"], max(far - 0.3 * LENGTH[kind], 1.0), far
        )
        c, s = math.cos(z[0]), math.sin(z[0])
        turn = np.array([[c, -s], [s, c]])
        tr.x[:2] = eye[0] + far * c, eye[1] + far * s
        tr.p[:2, :2] = (
            turn @ np.diag([s_r ** 2, (far * math.sqrt(noise[0, 0]) + 0.3) ** 2]) @ turn.T
        )
        tr.p[2, 2] = tr.p[3, 3] = (0.05 if kind == "buoy" else USUAL_SPEED) ** 2
        tr.p[5, 5] = self.wave ** 2
        # the angle is well known, so width and distance are right or wrong together
        if len(z) == 3:
            tr.x[4] = angle + math.log(far)
            tr.p[4, 4] = (s_r / far) ** 2 + noise[2, 2]
            tr.p[4, :2] = tr.p[:2, 4] = np.array([c, s]) * s_r ** 2 / far
            tr.sight = o["azimuth"]
        self._shape(tr, o, z[0], far)
        tr.edge, tr.half = self._join(tr, o, t)[0], cut
        tr.last["kamera"] = t
        self.tracks.append(tr)
        return True

    # LiDAR

    def lidar(self, t, objects, eye):
        self._to(t)
        # hull parts within reach of the LiDAR right now, with the velocity of the vessel they
        # belong to
        self.echoes = []
        cost = np.full((len(self.tracks), len(objects)), 1e6)
        for i, tr in enumerate(self.tracks):
            for j, o in enumerate(objects):
                e, h, noise, gap = self._near(tr, o, eye)
                if gap < (3.0 if tr.kind == "boat" else 1.5) + 1.5 * min(tr.sigma, 6.0):
                    d = float(e @ np.linalg.solve(h @ tr.p @ h.T + noise, e))
                    if d < 3 * GATE:
                        cost[i, j] = d + gap
        cost -= 100
        used = set()
        for i, j in zip(*linear_sum_assignment(cost)) if cost.size else ():
            if cost[i, j] > 1e5:
                continue
            used.add(j)
            tr = self.tracks[i]
            e, h, noise, _ = self._near(tr, objects[j], eye)
            tr.correct(e, h, noise)
            tr.vote("object", 0.01)
            self._hit(tr, t, "lidar")
        for j, o in enumerate(objects):
            gaps = [(self._near(tr, o, eye)[3], tr) for tr in self.tracks if tr.confirmed]
            gap, tr = min(gaps, key=lambda q: q[0]) if gaps else (99.0, None)
            self.echoes.append(
                (
                    t,
                    o["center_x"],
                    o["center_y"],
                    o["width"],
                    *(tr.x[2:4] if gap < 4.0 and tr.moving else (0.0, 0.0)),
                )
            )
            if j in used or o["range"] > 11.0 or gap < (3.0 if tr and tr.kind == "boat" else 1.5):
                continue  # another part of a hull that already has a track
            self.count += 1
            c = np.array([o["center_x"], o["center_y"]])
            away = c - np.array(eye[:2])
            c = c + away / max(np.linalg.norm(away), 0.1) * min(o["width"], 3.0) * 0.3
            tr = Track(
                self.count,
                t,
                "object",
                [*c, 0, 0],
                np.diag([0.8 ** 2, 0.8 ** 2, 1.2 ** 2, 1.2 ** 2]),
            )
            tr.length = max(1.0, o["width"])
            tr.p[5, 5] = self.wave ** 2
            tr.last["lidar"] = t
            self.tracks.append(tr)
        for tr in self.tracks:
            if math.hypot(tr.x[0] - eye[0], tr.x[1] - eye[1]) - tr.length / 2 < 8.0:
                tr.tries += 0.3
        self._tidy(t)

    def _near(self, tr, o, eye):
        """Nearest point of the hull of the track against the measured one, and the free gap
        between the group of points and the hull.
        """
        away = tr.x[:2] - np.array(eye[:2])
        az = math.atan2(away[1], away[0])
        u = np.array([math.cos(az), math.sin(az)])
        edge = tr.x[:2] - u * tr.reach(az)
        m = np.array([o["x"], o["y"]])
        e = m - edge
        h = np.eye(2, 6)
        along = 0.25 + 0.03 * o["range"] + 0.1 * tr.beam
        across = 0.3 + 0.35 * tr.length / 2 + 0.2 * o["width"]
        turn = np.array([[u[0], -u[1]], [u[1], u[0]]])
        noise = turn @ np.diag([along ** 2, across ** 2]) @ turn.T
        c = np.array([o["center_x"], o["center_y"]]) - tr.x[:2]
        d = float(np.linalg.norm(c))
        gap = d - (tr.radius(math.atan2(c[1], c[0])) if d > 0.1 else 0) - o["width"] / 2
        return e, h, noise, gap

    # Housekeeping

    def _to(self, t):
        for tr in self.tracks:
            tr.predict(t, self.wave)

    def _hit(self, tr, t, sensor):
        tr.hits += 1
        tr.missed = 0
        tr.seen = t
        tr.last[sensor] = t
        if tr.kind == "buoy":
            tr.x[2:4] *= 0.9
        tr.judge()
        if not tr.confirmed and tr.hits >= 4 and t - tr.born >= 0.5 and tr.hits > 0.45 * tr.tries:
            tr.confirmed = True

    def _tidy(self, t):
        keep = []
        for tr in self.tracks:
            age = t - tr.seen
            if not tr.confirmed and (age > 1.2 or tr.tries > 12 and tr.hits < 0.4 * tr.tries):
                continue
            if tr.confirmed and (
                tr.missed > 12
                or tr.sigma > max(
                    25.0, 0.6 * math.hypot(tr.x[0] - self.place[0], tr.x[1] - self.place[1])
                )
                or age > (12.0 if self._in_view(tr, t) else 45.0)
            ):
                continue
            keep.append(tr)
        keep.sort(key=lambda q: (-q.confirmed, -q.hits))
        out = []
        for tr in keep:  # two tracks on one vessel: the one with more hits stays
            twin = False
            for other in out:
                if tr.strange(other.kind) > 5 and other.strange(tr.kind) > 5:
                    continue  # a boat and a buoy, both seen for a while
                d = tr.x[:2] - other.x[:2]
                near = 0.35 * (tr.length + other.length)
                s = tr.p[:2, :2] + other.p[:2, :2]
                if np.hypot(*d) < near and np.hypot(*(tr.x[2:4] - other.x[2:4])) < 2.0 or (
                    not tr.confirmed and np.hypot(*d) < 3 * near and d @ np.linalg.solve(s, d) < 4
                ):
                    twin = True
                    break
            if not twin:
                out.append(tr)
        self.tracks = out

    def _in_view(self, tr, t):
        az = math.atan2(tr.x[1] - self.place[1], tr.x[0] - self.place[0])
        return any(
            t - seen < 2.0 and abs(wrap(az - forward)) < HALF_FOV
            for seen, forward in self.views.values()
        )

    def confirmed(self):
        return [tr for tr in self.tracks if tr.confirmed]
