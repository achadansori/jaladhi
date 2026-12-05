"""RPLIDAR A2M12 on the water: correction of the range error measured in the paper, own masts taken
out, points grouped into objects.
"""

import math

import numpy as np

# Table II of the paper: true distance and what the A2M12 showed on the water, m
TRUE = np.array([0, 0.5, 1, 2, 3, 4, 5, 6, 8, 10, 12.0])
WATER = np.array([0, 0.515, 1.03, 2.05, 3.10, 4.20, 5.35, 6.40, 8.50, 10.60, 12.80])
MOUNT = (0.235, 0.0, 0.563)       # laser plane from the vessel origin m
OWN = (-1.05, 0.85, -0.55, 0.55)  # own hull, masts and box: x from, x to, y from, y to


def correct(ranges):
    return np.interp(ranges, WATER, TRUE)


def objects(ranges, angles, attitude, position, least=3):
    """Scan -> objects in the local frame. attitude: roll, pitch, yaw; position: x, y of the vessel
    origin.
    """
    r = np.asarray(ranges, float)
    ok = np.isfinite(r) & (r > 0.2) & (r < 13.0)
    r, a = correct(r[ok]), np.asarray(angles, float)[ok]
    x, y = MOUNT[0] + r * np.cos(a), MOUNT[1] + r * np.sin(a)
    ok = ~((x > OWN[0]) & (x < OWN[1]) & (y > OWN[2]) & (y < OWN[3]))
    x, y, r, a = x[ok], y[ok], r[ok], a[ok]
    if len(r) < least:
        return []
    order = np.argsort(a)
    x, y, r, a = x[order], y[order], r[order], a[order]
    gap = np.hypot(np.diff(x), np.diff(y)) > np.maximum(0.45, 0.10 * np.minimum(r[1:], r[:-1]))
    start = np.concatenate([[0], np.nonzero(gap)[0] + 1, [len(r)]])
    groups = [np.arange(i, j) for i, j in zip(start[:-1], start[1:])]
    if len(groups) > 1 and math.hypot(x[0] - x[-1], y[0] - y[-1]) < max(0.45, 0.10 * r[0]):
        # one object across the end of the scan
        groups[0] = np.concatenate([groups.pop(), groups[0]])
    roll, pitch, yaw = attitude
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for g in groups:
        if len(g) < least:
            continue
        # the laser plane leans with the vessel, which shortens the distance over the water a
        # little
        u, v = x[g] * math.cos(pitch), y[g] * math.cos(roll)
        px, py = position[0] + c * u - s * v, position[1] + s * u + c * v
        k = int(np.argmin(r[g]))
        out.append(
            dict(
                x=float(px[k]),
                y=float(py[k]),
                range=float(r[g][k]),
                bearing=float(a[g][k]),
                width=float(math.hypot(px[0] - px[-1], py[0] - py[-1])),
                center_x=float((px.max() + px.min()) / 2),
                center_y=float((py.max() + py.min()) / 2),
                points=len(g),
            )
        )
    return out
