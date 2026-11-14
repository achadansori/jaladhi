"""Lines of one demihull of Jaladhi: the only place where the hull shape is defined.

FreeCAD (jaladhi.py) draws the hull from these lines and analysis/ computes hydrostatics,
resistance and wave loads from them. Hard chine, so it can be built from flat balsa or plywood
panels like the first Jaladhi. Units m.
Axes: x forward from midship, y to port, z up from the keel.
"""

import numpy as np

LOA = 1.80      # length over all
SPACING = 0.70  # between the centre planes of the two hulls
SKIN = 0.004    # thickness of the balsa and glass sandwich

#            x from transom   keel z   chine y   chine z   deck y    deck z
STATIONS = np.array([
    [0.000, 0.045, 0.088, 0.088, 0.104, 0.300],
    [0.200, 0.016, 0.095, 0.068, 0.110, 0.300],
    [0.450, 0.000, 0.099, 0.056, 0.113, 0.300],
    [0.750, 0.000, 0.099, 0.055, 0.113, 0.301],
    [1.050, 0.002, 0.092, 0.060, 0.111, 0.305],
    [1.300, 0.012, 0.075, 0.078, 0.101, 0.314],
    [1.500, 0.042, 0.051, 0.116, 0.081, 0.327],
    [1.650, 0.104, 0.027, 0.178, 0.053, 0.341],
    [1.750, 0.196, 0.011, 0.258, 0.026, 0.352],
    [1.800, 0.290, 0.004, 0.318, 0.007, 0.360]])


def pchip(x, y, q):
    """Monotone cubic interpolation (Fritsch and Carlson), so the lines never overshoot between
    stations.
    """
    h, d = np.diff(x), np.diff(y) / np.diff(x)
    m = np.zeros_like(y)
    s = d[:-1] * d[1:] > 0
    w1, w2 = 2 * h[1:] + h[:-1], h[1:] + 2 * h[:-1]
    m[1:-1][s] = (w1 + w2)[s] / (w1[s] / d[:-1][s] + w2[s] / d[1:][s])
    m[0], m[-1] = d[0], d[-1]
    i = np.clip(np.searchsorted(x, q, side="right") - 1, 0, len(h) - 1)
    t = (q - x[i]) / h[i]
    return ((1 + 2 * t) * (1 - t) ** 2 * y[i] + t * (1 - t) ** 2 * h[i] * m[i]
            + t * t * (3 - 2 * t) * y[i + 1] + t * t * (t - 1) * h[i] * m[i + 1])


def lines(n=61, inset=0.0):
    """x, keel z, chine y, chine z, deck y, deck z at n places; inset > 0 gives the inside of the
    skin.
    """
    s = STATIONS
    q = np.linspace(inset, LOA - (0.075 if inset else 0), n)
    k, cy, cz, dy, dz = (pchip(s[:, 0], s[:, j], q) for j in range(1, 6))
    if inset:
        cy, dy = np.maximum(cy - 1.05 * inset, 1e-3), np.maximum(dy - 1.05 * inset, 1.5e-3)
        k, cz, dz = k + 1.15 * inset, cz + 0.5 * inset, dz - inset
        k = np.minimum(k, cz - 1e-3)
    return q - LOA / 2, k, cy, cz, dy, dz


def section(x):
    """Half section (y, z) from keel to deck at one x."""
    s = STATIONS
    k, cy, cz, dy, dz = (
        float(pchip(s[:, 0], s[:, j], np.array([x + LOA / 2]))[0]) for j in range(1, 6)
    )
    return np.array([(0, k), (cy, cz), (dy, dz)])


def mesh(n=121):
    """Closed triangle mesh of one demihull around its own centre plane: vertices (m), faces
    (outward normals).
    """
    x, k, cy, cz, dy, dz = lines(n)
    o = np.zeros_like(x)
    # (n, 5, 3), seen from ahead: keel, port, starboard
    ring = np.stack(
        [
            np.stack([x, o, k], 1), np.stack([x, cy, cz], 1), np.stack([x, dy, dz], 1),
            np.stack([x, -dy, dz], 1), np.stack([x, -cy, cz], 1),
        ],
        1,
    )
    v, f = ring.reshape(-1, 3), []
    for i in range(n - 1):
        for j in range(5):
            a, b = i * 5 + j, i * 5 + (j + 1) % 5
            f += [(a, a + 5, b + 5), (a, b + 5, b)]
    e = (n - 1) * 5
    for a, b in ((1, 2), (2, 3), (3, 4)):  # transom and stem
        f += [(0, a, b), (e, e + b, e + a)]
    f = np.array(f)
    a, b, c = (v[f[:, i]] for i in range(3))
    if np.einsum("ij,ij->", a, np.cross(b, c)) < 0:
        f = f[:, ::-1]
    return v, f


def both(n=121):
    """The two hulls as one mesh."""
    v, f = mesh(n)
    return (
        np.concatenate([v + (0, SPACING / 2, 0), v - (0, SPACING / 2, 0)]),
        np.concatenate([f, f + len(v)]),
    )
