"""Small 3D frame solver (straight beams, 6 degrees of freedom per node) for the aluminium frame
between the hulls. N, m.
"""

import numpy as np


class Rangka:
    def __init__(self):
        self.nodes, self.beams = [], []

    def node(self, *p):
        self.nodes.append(p)
        return len(self.nodes) - 1

    def beam(self, a, b, e, g, area, iy, iz, j, name=""):
        self.beams.append((a, b, e, g, area, iy, iz, j, name))

    @staticmethod
    def _local(length, e, g, area, iy, iz, j):
        k = np.zeros((12, 12))
        k[np.ix_([0, 6], [0, 6])] = e * area / length * np.array([[1, -1], [-1, 1]])
        k[np.ix_([3, 9], [3, 9])] = g * j / length * np.array([[1, -1], [-1, 1]])
        for i, dof, s in ((iz, [1, 5, 7, 11], 1), (iy, [2, 4, 8, 10], -1)):
            a, b, c = 6 * length * s, 4 * length * length, 2 * length * length
            shape = [[12, a, -12, a], [a, b, -a, c], [-12, -a, 12, -a], [a, c, -a, b]]
            k[np.ix_(dof, dof)] += e * i / length ** 3 * np.array(shape)
        return k

    def _turn(self, a, b):
        d = np.subtract(self.nodes[b], self.nodes[a])
        length = np.linalg.norm(d)
        x = d / length
        up = np.array([0, 0, 1.0]) if abs(x[2]) < 0.9 else np.array([0, 1.0, 0])
        y = np.cross(up, x)
        y /= np.linalg.norm(y)
        r = np.stack([x, y, np.cross(x, y)])
        t = np.zeros((12, 12))
        for i in range(4):
            t[3 * i:3 * i + 3, 3 * i:3 * i + 3] = r
        return length, t

    def solve(self, loads, fixed):
        """loads {node: (fx, fy, fz, mx, my, mz)}, fixed {node: list of dof}. Returns displacements
        (n, 6) and end forces per beam (12) in local axes.
        """
        n = 6 * len(self.nodes)
        k, f = np.zeros((n, n)), np.zeros(n)
        for a, b, *p, _ in self.beams:
            length, t = self._turn(a, b)
            q = np.r_[6 * a:6 * a + 6, 6 * b:6 * b + 6]
            k[np.ix_(q, q)] += t.T @ self._local(length, *p) @ t
        for i, v in loads.items():
            f[6 * i:6 * i + 6] += v
        free = np.setdiff1d(np.arange(n), [6 * i + d for i, ds in fixed.items() for d in ds])
        u = np.zeros(n)
        u[free] = np.linalg.solve(k[np.ix_(free, free)], f[free])
        ends = []
        for a, b, *p, _ in self.beams:
            length, t = self._turn(a, b)
            ends.append(self._local(length, *p) @ t @ u[np.r_[6 * a:6 * a + 6, 6 * b:6 * b + 6]])
        return u.reshape(-1, 6), np.array(ends)


# aluminium profile 40 x 40 light: item 8 40x40 light, 6.46 cm2, 9.00 cm4, torsion 1.36 cm4; EN
# AW-6063 T66: 0.2 % proof stress 200 MPa
E, SHEAR, AREA, INERTIA, TORSION, YIELD = 70e9, 27e9, 6.46e-4, 9.0e-8, 1.36e-8, 200e6


def catamaran(
    mass, factor, bow=0.60, stern=-0.80, x_aft=-0.65, x_fwd=0.11, half=0.35, z_deck=0.30,
    z_beam=0.44,
):
    """Worst case: the whole boat, 'factor' times its weight, rests on the bow of one hull and the
    stern of the other. Returns stress in Pa, twist in degrees.
    """
    r = Rangka()
    al = (E, SHEAR, AREA, INERTIA, INERTIA, TORSION)
    # a hull is far stiffer than the frame
    hull = (E, SHEAR, 40 * AREA, 400 * INERTIA, 400 * INERTIA, 400 * TORSION)
    top, end = {}, {}
    for s in (1, -1):
        p = [r.node(x, s * half, z_deck) for x in (stern, x_aft, x_fwd, bow)]
        for a, b in zip(p, p[1:]):
            r.beam(a, b, *hull, "lambung")
        end[s] = (p[0], p[-1])
        for x, q in ((x_aft, p[1]), (x_fwd, p[2])):
            top[x, s] = r.node(x, s * half, z_beam)
            r.beam(q, top[x, s], *al, "tiang")
    mid = {}
    for x in (x_aft, x_fwd):
        a, b = r.node(x, 0.23, z_beam), r.node(x, -0.23, z_beam)
        mid[x] = (a, b)
        for i, j in ((top[x, 1], a), (a, b), (b, top[x, -1])):
            r.beam(i, j, *al, "melintang")
    for i in (0, 1):
        r.beam(mid[x_aft][i], mid[x_fwd][i], *al, "memanjang")
    w = mass * 9.81 * factor
    # deck gear on the frame, hulls carry the rest
    load = {n: (0, 0, -w * 0.31 / 4, 0, 0, 0) for n in (*mid[x_aft], *mid[x_fwd])}
    for s in (1, -1):
        for n, share in zip((end[s][0] + 1, end[s][0] + 2), (0.6, 0.4)):
            load[n] = (0, 0, -w * 0.69 / 2 * share, 0, 0, 0)
    # six supports: statically determinate
    u, ends = r.solve(load, {end[1][1]: (0, 1, 2, 3), end[-1][0]: (1, 2)})
    stress = {}
    for (*_, name), f in zip(r.beams, ends):
        if name == "lambung":
            continue
        for q in (f[:6], f[6:]):
            bend = (abs(q[4]) + abs(q[5])) * 0.02 / INERTIA + abs(q[0]) / AREA
            shear = abs(q[3]) * 0.02 / TORSION
            stress[name] = max(stress.get(name, 0), np.hypot(bend, np.sqrt(3) * shear))
    twist = np.degrees(
        abs((u[end[1][1], 2] - u[end[1][0], 2]) - (u[end[-1][1], 2] - u[end[-1][0], 2]))
        / (bow - stern)
    )
    return stress, twist
