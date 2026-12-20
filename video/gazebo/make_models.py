"""Two models that only the video needs, in metres: a wind turbine with the size of the NREL 5 MW
reference turbine (rotor 126 m, hub at 90 m) and a 100 m lattice mast for wind measurements at sea.
"""

import math
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
COLOUR = dict(
    white=(0.84, 0.86, 0.87), yellow=(0.93, 0.68, 0.08), red=(0.78, 0.13, 0.08),
    grey=(0.42, 0.45, 0.47), dark=(0.10, 0.11, 0.12),
)


class Mesh:
    def __init__(self):
        self.v, self.n, self.f = [], [], []

    def grid(self, p, colour, smooth=True):
        """p: rows x columns x 3, closed along the columns; normals from the neighbours."""
        p = np.asarray(p, float)
        a, b = np.gradient(p, axis=0), np.roll(p, -1, 1) - np.roll(p, 1, 1)
        n = np.cross(b, a)
        n /= np.maximum(np.linalg.norm(n, axis=2, keepdims=True), 1e-9)
        k, (r, c) = len(self.v), p.shape[:2]
        self.v += p.reshape(-1, 3).tolist()
        self.n += n.reshape(-1, 3).tolist()
        for i in range(r - 1):
            for j in range(c):
                q = [
                    k + i * c + j, k + i * c + (j + 1) % c, k + (i + 1) * c + (j + 1) % c,
                    k + (i + 1) * c + j,
                ]
                self.f += [(colour, q[0], q[1], q[2]), (colour, q[0], q[2], q[3])]
        return self

    def tube(self, a, b, ra, rb, colour, sides=20, caps=True):
        a, b = np.asarray(a, float), np.asarray(b, float)
        d = (b - a) / np.linalg.norm(b - a)
        u = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
        u /= np.linalg.norm(u)
        w = np.cross(d, u)
        t = np.arange(sides) * 2 * math.pi / sides
        ring = np.outer(np.cos(t), u) + np.outer(np.sin(t), w)
        self.grid([a + ra * ring, b + rb * ring], colour)
        if caps:
            for c, r, s in ((a, ra, -1), (b, rb, 1)):
                k = len(self.v)
                self.v += [c.tolist(), *(c + r * ring).tolist()]
                self.n += [(s * d).tolist()] * (sides + 1)
                for j in range(sides):
                    q = (k + 1 + j, k + 1 + (j + 1) % sides)
                    self.f.append((colour, k, *(q if s > 0 else q[::-1])))
        return self

    def box(self, centre, half, colour):
        c, h = np.asarray(centre, float), np.asarray(half, float)
        for ax in range(3):
            for s in (-1, 1):
                n = np.zeros(3)
                n[ax] = s
                u, w = np.roll(np.eye(3)[ax], 1), np.roll(np.eye(3)[ax], 2)
                k = len(self.v)
                for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    self.v.append((c + h * (n + i * u + j * w)).tolist())
                    self.n.append(n.tolist())
                q = [k, k + 1, k + 2, k + 3] if s > 0 else [k, k + 3, k + 2, k + 1]
                self.f += [(colour, *q[:3]), (colour, q[0], q[2], q[3])]
        return self

    def save(self, name):
        d = HERE / "model" / name
        (d / "meshes").mkdir(parents=True, exist_ok=True)
        (d / "model.config").write_text(f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
</model>
""")
        (d / "model.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{name}">
    <static>true</static>
    <link name="l">
      <visual name="v">
        <geometry><mesh><uri>model://{name}/meshes/{name}.obj</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
""")
        used = sorted({f[0] for f in self.f})
        with open(d / "meshes" / f"{name}.mtl", "w") as o:
            for c in used:
                r, g, b = COLOUR[c]
                o.write(f"newmtl {c}\nKa {r} {g} {b}\nKd {r} {g} {b}\n")
                o.write("Ks 0.12 0.12 0.12\nNs 30\nd 1.0\n\n")
        with open(d / "meshes" / f"{name}.obj", "w") as o:
            o.write(f"mtllib {name}.mtl\no {name}\n")
            o.writelines("v %.3f %.3f %.3f\n" % tuple(p) for p in self.v)
            o.writelines("vn %.3f %.3f %.3f\n" % tuple(p) for p in self.n)
            for c in used:
                o.write(f"usemtl {c}\n")
                o.writelines(
                    "f %d//%d %d//%d %d//%d\n" % (a + 1, a + 1, b + 1, b + 1, e + 1, e + 1)
                    for q, a, b, e in self.f
                    if q == c
                )
        print(name, len(self.f), "triangles")


HUB = 90.0


def turbine():
    m = Mesh()
    m.tube((0, 0, -6), (0, 0, 16), 3.0, 3.0, "yellow", 32)
    m.tube((0, 0, 16), (0, 0, 16.6), 4.6, 4.6, "grey", 32)
    for i in range(16):
        x, y = 4.5 * math.cos(i * math.pi / 8), 4.5 * math.sin(i * math.pi / 8)
        m.tube((x, y, 16.6), (x, y, 17.8), 0.06, 0.06, "yellow", 5, False)
    m.tube((0, 0, 16.6), (0, 0, HUB - 2.2), 3.0, 1.94, "white", 36)
    y = np.linspace(0, 2 * math.pi, 24, endpoint=False)  # nacelle: rounded box, loft along x

    def sec(x, w, h):
        return np.column_stack(
            [
                np.full(24, x),
                w * np.sign(np.cos(y)) * np.abs(np.cos(y)) ** 0.45,
                HUB + 0.2 + h * np.sign(np.sin(y)) * np.abs(np.sin(y)) ** 0.45,
            ]
        )

    m.grid(
        [
            sec(x, w, h)[::-1]
            for x, w, h in (
                (-10.2, 0.1, 0.1), (-10.0, 1.5, 1.6), (-9.2, 1.9, 1.95), (0, 2.1, 2.15),
                (3.2, 1.95, 2.0), (3.6, 1.6, 1.6),
            )
        ],
        "white",
    )
    m.save("turbine")
    r = Mesh()  # origin at the hub, turns about x
    a = np.linspace(0, 2 * math.pi, 28, endpoint=False)
    r.grid(
        [
            np.column_stack([np.full(28, x), q * np.cos(a), q * np.sin(a)])[::-1]
            for x, q in (
                (-1.6, 1.75), (0.0, 1.8), (1.2, 1.55), (2.1, 1.0), (2.6, 0.35), (2.7, 0.01)
            )
        ],
        "white",
    )
    s = np.linspace(0, 2 * math.pi, 22, endpoint=False)
    for b in range(3):
        rows = []
        for rad, chord, thick, twist in (
            (1.4, 3.4, 1.00, 13.3), (8, 3.6, 0.90, 13.3), (13, 4.2, 0.50, 12.8),
            (18, 4.6, 0.34, 11.0), (28, 4.0, 0.25, 7.8), (38, 3.3, 0.21, 5.0),
            (48, 2.7, 0.18, 2.6), (57, 2.1, 0.18, 0.8), (61.5, 1.3, 0.18, 0.1),
            (63, 0.35, 0.18, 0.1),
        ):
            blunt = min(1.0, max(0.0, (thick - 0.45) / 0.55))
            # round at the root, thin at the trailing edge further out
            u = 0.5 * np.cos(s) + 0.18 * (1 - blunt)
            w = (
                0.5 * np.sin(s) * thick
                * (blunt + (1 - blunt) * np.clip(0.55 + 0.75 * (np.cos(s)), 0.04, 1.15) ** 0.7)
            )
            c, d = math.cos(math.radians(twist)), math.sin(math.radians(twist))
            x, t = chord * (w * c - u * d), chord * (u * c + w * d)
            q = 2 * math.pi * b / 3
            rows.append(
                np.column_stack(
                    [x, t * math.cos(q) - rad * math.sin(q), t * math.sin(q) + rad * math.cos(q)]
                )
            )
        r.grid([k[::-1] for k in rows], "white")
    r.save("rotor")


def mast(top=100.0, foot=13.0):
    m = Mesh()
    m.tube((0, 0, -6), (0, 0, foot - 1), 2.0, 2.0, "yellow", 28)
    m.tube((0, 0, foot - 1), (0, 0, foot), 5.0, 5.0, "grey", 8)
    for i in range(12):
        x, y = 4.8 * math.cos(i * math.pi / 6), 4.8 * math.sin(i * math.pi / 6)
        m.tube((x, y, foot), (x, y, foot + 1.2), 0.05, 0.05, "yellow", 5, False)
    m.box((2.2, 1.8, foot + 1.1), (1.2, 0.9, 1.1), "white")

    def wide(z):
        return 1.9 - 1.45 * (z - foot) / (top - foot)

    def corner(k, z):
        a = math.pi / 4 + k * math.pi / 2
        return np.array([wide(z) * math.cos(a), wide(z) * math.sin(a), z])

    z = foot
    level = 0
    while z < top - 0.5:
        e = min(z + 1.55 * wide(z) + 0.6, top)
        band = "red" if int((z - foot) / 12.5) % 2 == 0 else "white"
        for k in range(4):
            m.tube(corner(k, z), corner(k, e), 0.13, 0.13, band, 7, False)
            m.tube(corner(k, z), corner(k + 1, e), 0.065, 0.065, band, 5, False)
            m.tube(corner(k + 1, z), corner(k, e), 0.065, 0.065, band, 5, False)
            m.tube(corner(k, e), corner(k + 1, e), 0.07, 0.07, band, 5, False)
        z, level = e, level + 1
    for h in (40, 60, 80, 99):
        for s in (-1, 1):
            tip = s * (wide(h) + 5.0)
            m.tube((0, 0, h), (tip, 0, h), 0.09, 0.07, "grey", 6)
            m.tube((tip, 0, h), (tip, 0, h + 1.2), 0.06, 0.06, "grey", 6)
            for k in range(3):
                a = k * 2 * math.pi / 3 + 0.4
                c = np.array([tip + 0.55 * math.cos(a), 0.55 * math.sin(a), h + 1.3])
                m.tube((tip, 0, h + 1.3), c, 0.03, 0.03, "dark", 5)
                m.tube(c - [0, 0, 0.16], c + [0, 0, 0.16], 0.20, 0.20, "dark", 8)
    m.tube((0, 0, top), (0, 0, top + 3.5), 0.05, 0.03, "grey", 6)
    m.save("mast")


if __name__ == "__main__":
    turbine()
    mast()
