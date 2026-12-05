"""Which steering rule of COLREG applies between Jaladhi and another vessel in sight.

Rule 13, overtaking: coming up from more than 22.5 degrees abaft the beam of the other. The
    overtaking vessel keeps clear, and it stays an overtaking vessel until it is finally past and
    clear (13d).
Rule 14, head-on: reciprocal or nearly reciprocal courses, each ahead or nearly ahead of the other.
    Both alter course to starboard.
Rule 15, crossing: the vessel that has the other on her own starboard side keeps out of the way and
    avoids crossing ahead of the other.
Rule 17, stand-on vessel: keeps course and speed (a i), may act as soon as it is apparent that the
    other does not (a ii), must act when the other alone can no longer avoid the collision (b), and
    does not turn to port for a vessel on her own port side (c).

Rule 18 (fishing, sailing and restricted vessels) needs shapes and lights that the three YOLO
classes do not hold. It is not used here.
"""

import math

from .frames import wrap

STERN = math.radians(112.5)  # more than 22.5 degrees abaft the beam
AHEAD = math.radians(22.5)
FREE, STILL = "bebas", "diam"
HEAD_ON = "berhadapan"
GIVE_WAY = "silang kanan"
STAND_ON = "silang kiri"
OVERTAKING = "menyusul"
OVERTAKEN = "disusul"
TEXT = {
    FREE: "tidak ada risiko tabrakan",
    STILL: "benda diam, hindari dari sisi yang lapang",
    HEAD_ON: "Aturan 14: berhadapan, belok ke kanan",
    GIVE_WAY: "Aturan 15: memotong dari kanan, beri jalan dan lewat di buritannya",
    STAND_ON: "Aturan 17: memotong dari kiri, pertahankan haluan dan kecepatan",
    OVERTAKING: "Aturan 13: menyusul, beri ruang",
    OVERTAKEN: "Aturan 13 dan 17: disusul, pertahankan haluan dan kecepatan",
}


def approach(dx, dy, dvx, dvy):
    """Time and distance of closest approach of two points; dx, dy from own to other, dv = velocity
    of the other minus the own.
    """
    v2 = dvx * dvx + dvy * dvy
    t = 0.0 if v2 < 1e-6 else -(dx * dvx + dy * dvy) / v2
    s = max(t, 0.0)
    return t, math.hypot(dx + dvx * s, dy + dvy * s)


def situation(own, other):
    """own and other: x, y, course (rad), speed. Returns the rule for the own vessel."""
    if other[3] < 0.45:
        return STILL
    dx, dy = other[0] - own[0], other[1] - own[1]
    bearing = wrap(math.atan2(dy, dx) - own[2])     # of the other from the own bow, port positive
    aspect = wrap(math.atan2(-dy, -dx) - other[2])  # of the own vessel from the bow of the other
    if abs(aspect) > STERN and own[3] > other[3] * 0.8:
        return OVERTAKING
    if abs(bearing) > STERN:
        return OVERTAKEN
    if abs(bearing) < AHEAD and abs(wrap(other[2] - own[2] - math.pi)) < AHEAD:
        return HEAD_ON
    return GIVE_WAY if bearing < 0 else STAND_ON


class Encounter:
    """Rule for one vessel over time. The rule is settled when the danger begins and stays until
    the vessels are clear of each other.
    """

    RISK, HORIZON = 22.0, 75.0  # m between hulls, s
    # a stand-on vessel acts when the hulls would surely come closer than 9 m within 26 s
    ACT_TIME, ACT_ROOM = 26.0, 9.0
    # s, and from here even if distance and speed of the other are not known well
    ACT_LATEST = 18.0
    LAST = 9.0  # s, from here every way out is allowed

    def __init__(self):
        self.role = FREE
        self.act = False
        self.extremis = False
        self.since = None
        self.trust = False
        self.start = None  # own place when the danger began
        self.cpa, self.tcpa = float("inf"), 0.0
        self.doubt = 0.0
        self.clear = 0.0

    def update(self, t, own, other, room, settled, steady=True, dt=1.0, blur=(0.0, 0.0), leg=None):
        """own, other: x, y, course, speed, own course being the planned one; room: half sizes of
        both hulls m; settled: the other's course is known well; steady: Jaladhi already sails the
        planned course, which is what others count on; blur: scatter of distance m and closing
        speed m/s; leg: direction of the leg. It decides on the rule, so that a vessel from ahead
        stays head-on while Jaladhi steers back to its line at an angle.
        """
        seen = (own[0], own[1], own[2] if leg is None else leg, own[3])
        vo = own[3] * math.cos(own[2]), own[3] * math.sin(own[2])
        vt = other[3] * math.cos(other[2]), other[3] * math.sin(other[2])
        dx, dy = other[0] - own[0], other[1] - own[1]
        self.tcpa, d = approach(dx, dy, vt[0] - vo[0], vt[1] - vo[1])
        self.cpa = max(d - room, 0.0)
        now = math.hypot(dx, dy) - room
        closing = -(dx * (vt[0] - vo[0]) + dy * (vt[1] - vo[1])) / max(math.hypot(dx, dy), 0.1)

        # the bow of a long vessel is there before its middle
        def until(gap, speed):
            return (
                min(self.tcpa * closing / speed, max(gap - 0.4 * room, 0.0) / speed)
                if speed > 0.1
                else math.inf
            )

        touch = until(now, closing) if closing > 0.1 else self.tcpa
        sure = until(now + blur[0], closing - blur[1])
        risk = (0 < self.tcpa < self.HORIZON and self.cpa < self.RISK) or now < 8.0
        if self.role in (FREE, STILL) or (not settled and not self.act):
            if risk:
                self.start = self.start or (own[0], own[1])
                role = situation(seen, other)
                if (
                    role in (GIVE_WAY, STAND_ON)
                    and situation((*self.start, *seen[2:]), other) == OVERTAKING
                ):
                    # Rule 13 c and d: a slow vessel may show only when abeam that it moves, but
                    # Jaladhi came up from astern
                    role = OVERTAKING
                if role != self.role:
                    # a boat that seemed to lie still at first gets the same trust as any other
                    self.role, self.since, self.act, self.doubt = role, t, False, 0.0
                self.clear = 0.0
            elif self.role != FREE:
                self.clear += dt
        if self.role not in (FREE, STILL):  # Rule 8d and 13d: until finally past and clear
            past = self.tcpa < 0 and now > 6.0
            # a vessel that lies still now is a thing to steer round, nobody waits for it
            stopped = other[3] < 0.45
            self.clear = (
                self.clear + dt
                if past
                else self.clear + 0.5 * dt
                if stopped
                else self.clear + 0.25 * dt
                if not risk
                else 0.0
            )
        if self.clear > 3.0:
            self.role = FREE
            self.act = False
            self.extremis = False
            self.since = None
            self.clear = 0.0
            self.doubt = 0.0
        if self.tcpa < 0 and self.role in (FREE, STILL):
            self.start = None
        if self.role in (STAND_ON, OVERTAKEN):
            # "apparent" in Rule 17a(ii)
            danger = (
                self.tcpa > 0
                and self.cpa < self.ACT_ROOM
                and (sure < self.ACT_TIME or touch < self.ACT_LATEST)
            )
            self.doubt = self.doubt + dt if danger else max(0.0, self.doubt - dt)
            if self.doubt >= 2.0:
                self.act = True
        else:
            self.act = self.role not in (FREE,)
        self.extremis = self.tcpa > 0 and touch < self.LAST and self.cpa < 5.0
        now_role = self.role if self.role not in (FREE, STILL) else situation(seen, other)
        # it is up to the other vessel to keep clear
        self.trust = now_role in (STAND_ON, OVERTAKEN) and not self.act and steady
        return self.role
