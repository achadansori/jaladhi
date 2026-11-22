"""Hydrostatics, stability and calm-water resistance of a hull mesh (this replaces the Maxsurf step
of the paper).

All functions take plain numpy meshes, so test_hydro.py can check them against shapes with a known
answer. SI units.
"""

import numpy as np

RHO, G, NU = 1025.0, 9.81, 0.88e-6  # sea water at 28 degrees C


# Mesh

def rotation(roll=0.0, pitch=0.0, yaw=0.0):
    cr = np.cos(roll)
    sr = np.sin(roll)
    cp = np.cos(pitch)
    sp = np.sin(pitch)
    cy = np.cos(yaw)
    sy = np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def clip(tri):
    """The parts of the triangles (n, 3, 3) that lie below z = 0."""
    below = tri[:, :, 2] < 0
    n = below.sum(1)
    out = [tri[n == 3]]
    for keep in (1, 2):
        t, b = tri[n == keep], below[n == keep]
        if len(t):
            first = np.argmax(b if keep == 1 else ~b, 1)  # the corner that is alone on its side
            a, p, q = (t[np.arange(len(t)), (first + k) % 3] for k in range(3))
            u, w = (a + (a[:, 2] / (a[:, 2] - e[:, 2]))[:, None] * (e - a) for e in (p, q))
            out += (
                [np.stack([a, u, w], 1)]
                if keep == 1
                else [np.stack([u, p, q], 1), np.stack([u, q, w], 1)]
            )
    return np.concatenate(out)


def buoyancy(tri):
    """Volume, centre of buoyancy and wetted area of the part below z = 0. No lid is needed: seen
    from the origin it has no volume.
    """
    t = clip(tri)
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    n = np.cross(b - a, c - a)
    v = np.einsum("ij,ij->i", a, n) / 6
    vol = v.sum()
    return (
        vol,
        ((a + b + c) / 4 * v[:, None]).sum(0) / max(vol, 1e-12),
        np.linalg.norm(n, axis=1).sum() / 2,
    )


def waterplane(tri):
    """Area, centre of flotation and second moments about its own centre of the cut at z = 0
    (Green's theorem on the cut edges).
    """
    s = np.sign(tri[:, :, 2])
    s[s == 0] = 1
    t = tri[np.abs(s.sum(1)) == 1]
    edge = []
    for p in t:
        q = [
            p[i] + p[i][2] / (p[i][2] - p[j][2]) * (p[j] - p[i])
            for i, j in ((0, 1), (1, 2), (2, 0))
            if (p[i][2] < 0) != (p[j][2] < 0)
        ]
        n = np.cross(p[1] - p[0], p[2] - p[0])
        d = q[1] - q[0]
        edge.append(
            (q[0][:2], q[1][:2]) if n[0] * d[1] - n[1] * d[0] > 0 else (q[1][:2], q[0][:2])
        )
    e = np.array(edge)
    (x0, y0), (x1, y1) = e[:, 0].T, e[:, 1].T
    c = x0 * y1 - x1 * y0
    area = c.sum() / 2
    cx, cy = ((x0 + x1) * c).sum() / 6 / area, ((y0 + y1) * c).sum() / 6 / area
    ixx = ((y0 * y0 + y0 * y1 + y1 * y1) * c).sum() / 12
    iyy = ((x0 * x0 + x0 * x1 + x1 * x1) * c).sum() / 12
    return (
        area,
        np.array([cx, cy]),
        ixx - area * cy * cy,
        iyy - area * cx * cx,
        (e[..., 0].min(), e[..., 0].max()),
    )


# Floating position

def float_at(v, f, mass, cg, heel=0.0, start=(-0.1, 0.0)):
    """Sinkage and trim at which weight and buoyancy balance for a given heel. Returns z of the
    origin, pitch, mesh in the world, cg.
    """
    cg = np.asarray(cg, float)
    z, th = start

    def state(z, th):
        r = rotation(heel, th)
        tri = (v @ r.T + (0, 0, z))[f]
        vol, cb, wet = buoyancy(tri)
        return (
            np.array([RHO * vol - mass, (cb[0] - (r @ cg)[0]) * RHO * vol]),
            tri,
            vol,
            cb,
            r @ cg + (0, 0, z),
            wet,
        )

    for _ in range(60):
        e, *rest = state(z, th)
        if abs(e[0]) < 1e-4 * mass and abs(e[1]) < 1e-4 * mass:
            break
        h = 1e-4
        jac = np.stack([(state(z + h, th)[0] - e) / h, (state(z, th + h)[0] - e) / h], 1)
        step = np.linalg.lstsq(jac, -e, rcond=1e-6)[0]
        z, th = z + np.clip(step[0], -0.03, 0.03), th + np.clip(step[1], -0.05, 0.05)
    return z, th, rest


def righting_arm(v, f, mass, cg, heels):
    """GZ in m for each heel angle in radians, free to sink and trim."""
    out, start = [], (-0.1, 0.0)
    for h in heels:
        z, th, (_, _, cb, c, _) = float_at(v, f, mass, cg, h, start)
        start = (z, th)
        out.append(-(cb[1] - c[1]))
    return np.array(out)


# Resistance

def friction(u, length, wet, form=0.2):
    """ITTC 1957 line with a form factor."""
    re = np.maximum(u, 0.05) * length / NU
    return 0.5 * RHO * u ** 2 * wet * 0.075 / (np.log10(re) - 2) ** 2 * (1 + form)


def michell(u, x, z, y, spacing=0.0):
    """Wave resistance by Michell's thin-ship integral. y[i, j] is the half breadth at x[i] and
    depth z[j] < 0.

    With a spacing the result is for the two hulls of a catamaran, including how their waves add up
    or cancel.
    """
    k0 = G / u ** 2
    # lambda = 1 / cos(theta) takes the root out of the integral
    th = np.linspace(0, 1.5, 600)[:-1]
    lam = 1 / np.cos(th)
    dx, dz = np.diff(x), np.diff(z)
    slope = np.diff(y, axis=0) / dx[:, None]  # dy/dx per strip
    slope = (slope[:, 1:] + slope[:, :-1]) / 2
    xm, zm = (x[1:] + x[:-1]) / 2, (z[1:] + z[:-1]) / 2
    ez = np.exp(k0 * lam[:, None] ** 2 * zm) * dz
    ex = np.exp(1j * k0 * lam[:, None] * xm) * dx * np.sinc(k0 * lam[:, None] * dx / 2 / np.pi)
    amp = np.einsum("li,ij,lj->l", ex, slope, ez)
    pair = 4 * np.cos(0.5 * spacing * k0 * lam ** 2 * np.sin(th)) ** 2 if spacing else 1.0
    val = np.abs(amp) ** 2 * lam ** 3 * pair
    return 4 * RHO * G ** 2 / (np.pi * u ** 2) * np.trapz(val, th)


def offsets(v, f, z0, nx=161, nz=25):
    """Half breadths of one demihull below its waterline at height z0 above the keel: x, z, y[x,
    z].
    """
    lo, hi = v[:, 0].min(), v[:, 0].max()
    x = np.linspace(lo, hi, nx)
    z = -z0 * np.linspace(1, 0, nz) ** 1.0
    order = v.reshape(-1, 5, 3)  # rings of hull_form.mesh: keel, chine, deck, deck, chine
    y = np.zeros((nx, nz))
    for i, q in enumerate(x):
        k = np.clip(np.searchsorted(order[:, 0, 0], q) - 1, 0, len(order) - 2)
        t = (q - order[k, 0, 0]) / (order[k + 1, 0, 0] - order[k, 0, 0])
        r = order[k] * (1 - t) + order[k + 1] * t
        y[i] = np.interp(z + z0, r[:3, 2], r[:3, 1], left=0.0)
    return x, z, y
