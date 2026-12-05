"""Line of sight guidance along straight legs between waypoints.

The vessel aims at a point on the leg ahead of it, at most at the waypoint itself. So it comes back
to a waypoint that it had to leave aside for another vessel.
"""

import math

import numpy as np

from .frames import wrap


class Route:
    LOOKAHEAD, STEEPEST = 9.0, math.radians(50)  # m, rad
    REACHED, PASSED = 1.5, 3.5  # m to the waypoint; m beside it when going past from the front
    AGAIN = 3.0  # m along the leg between two looks that count as going past twice

    def __init__(self, points=(), start=None, speed=1.5):
        """points: x, y in the local frame; the first leg starts at start (or at the first point).
        """
        self.points = [tuple(p[:2]) for p in points]
        if start is not None:
            self.points = [tuple(start[:2])] + self.points
        self.leg, self.speed = 0, speed
        self.before = None  # distance still to go at the last look, None on a new leg
        # how often the vessel went past the waypoint too far off, in either direction; side of it
        # at the last count
        self.missed, self.side = 0, 1

    @property
    def done(self):
        return self.leg >= len(self.points) - 1

    def direction(self, leg=None):
        i = min(self.leg if leg is None else leg, len(self.points) - 2)
        (xa, ya), (xb, yb) = self.points[i], self.points[i + 1]
        return math.atan2(yb - ya, xb - xa)

    def locate(self, x, y):
        """Distance still to go on this leg and distance from the line (left is positive)."""
        a = self.direction()
        xb, yb = self.points[self.leg + 1]
        c, s = math.cos(a), math.sin(a)
        return (xb - x) * c + (yb - y) * s, (y - yb) * c - (x - xb) * s

    def bearing(self, x, y):
        """Course that alterations are counted from: along the leg, or back to the waypoint when
        the vessel is past it.
        """
        along, _ = self.locate(x, y)
        xb, yb = self.points[self.leg + 1]
        return self.direction() if along >= 0 else math.atan2(yb - y, xb - x)

    def off(self, x, y):
        """Distance from what is left of the route: this leg and the next one."""
        p = np.array(self.points[self.leg:self.leg + 3], float)
        q, best = np.stack([np.asarray(x, float), np.asarray(y, float)], -1), np.inf
        for a, b in zip(p[:-1], p[1:]):
            d = b - a
            f = np.clip(((q - a) @ d) / max(d @ d, 1e-9), 0, 1)
            best = np.minimum(best, np.linalg.norm(q - a - f[..., None] * d, axis=-1))
        return best

    def update(self, x, y):
        """Next leg when the waypoint is reached. A vessel that went past it farther off has to
        come back.
        """
        while not self.done:
            along, cross = self.locate(x, y)
            if (
                math.hypot(along, cross) < self.REACHED
                or (
                    self.before is not None
                    and self.before > 0 >= along
                    and abs(cross) < self.PASSED
                )
            ):
                self.skip()
            else:
                if self.before is None:
                    self.side = 1 if along > 0 else -1
                elif along * self.side < -self.AGAIN:
                    self.missed, self.side = self.missed + 1, -self.side
                self.before = along
                break
        return self.done

    def skip(self):
        """On to the next waypoint, also when this one can not be reached because a boat lies at
        anchor there.
        """
        self.leg, self.before, self.missed, self.side = self.leg + 1, None, 0, 1

    def aim(self, x, y):
        """Course over ground that brings the vessel back to the line, and the distance of the
        point it aims at.
        """
        along, cross = self.locate(x, y)
        ahead = min(along, max(self.LOOKAHEAD, abs(cross) / math.tan(self.STEEPEST)))
        return wrap(self.direction() + math.atan2(-cross, ahead)), math.hypot(ahead, cross)

    def course(self, x, y):
        return self.aim(x, y)[0]

    @staticmethod
    def corner(turn, distance, error):
        """Fastest speed at which a point at this distance and angle off the bow is still outside
        the turning circle; faster, the vessel would circle around it.
        """
        e = np.minimum(np.abs(error), math.pi / 2)
        return 0.4 * turn * distance / np.maximum(np.sin(e), 0.05)
