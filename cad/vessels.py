"""Obstacles for Jaladhi: wooden ferry boat, outrigger jukung, tug, lantern buoy, mooring buoy and
wellhead platform.

    cad/run_cad.sh vessels.py

Writes halangan.FCStd and png/halangan_*.png. Hull tables in m, everything else in mm. Every vessel
has its own origin at midship, on the centre line, at the waterline (x forward, y port, z up);
LAYOUT only spreads them in the FreeCAD file.

Main dimensions of the ferry boat: the typical boat between Gili Ketapang and Probolinggo,
11.53 x 3.12 m, draught 0.75 m, depth 1.40 m (ITS thesis, see README.md). The others are estimates.
"""

import collections
import math
import os
import pathlib
import sys
import time
import traceback

import FreeCAD as App
import FreeCADGui as Gui
import numpy as np
import Part

HERE = pathlib.Path(os.environ.get("JALADHI_CAD") or pathlib.Path(__file__).resolve().parent)
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True
from hull_form import pchip  # noqa: E402
from shapes import (  # noqa: E402
    BLACK, BLUE, DARK, GREEN, GREY, ORANGE, RED, RUBBER, STEEL, V, WHITE, X, Y, YELLOW, Z,
    ZINC, at, box, cone, cyl, frame, fuse, many, placed, prism, rbox, ring, side, spacing,
    text, tube,
)

LOG = open(HERE / "vessels.log", "w")
t0 = time.time()
WOOD = (0.45, 0.28, 0.14)
BAMBOO = (0.80, 0.66, 0.36)
SKIN_TONE = (0.50, 0.33, 0.22)
ANTIFOUL = (0.45, 0.10, 0.08)
TEAL = (0.05, 0.50, 0.52)
SKY = (0.18, 0.45, 0.80)
CREAM = (0.93, 0.90, 0.78)
NAVY = (0.06, 0.10, 0.25)
WINDOW = (0.10, 0.14, 0.17)
LAYOUT = {
    "perahu": (0, 0),
    "jukung": (0, 5500),
    "tunda": (0, -9500),
    "pelampung_merah": (9500, 4500),
    "pelampung_hijau": (12500, 4500),
    "pelampung_tambat": (9500, 0),
    "anjungan": (0, 26000),
}
LABEL = {
    "perahu": "Perahu kayu 11,5 m",
    "jukung": "Jukung bercadik 6,2 m",
    "tunda": "Kapal tunda 22 m",
    "pelampung_merah": "Pelampung suar merah",
    "pelampung_hijau": "Pelampung suar hijau",
    "pelampung_tambat": "Pelampung tambat",
    "anjungan": "Anjungan lepas pantai",
}


def log(*a):
    print(f"{time.time() - t0:5.1f} s", *a, file=LOG, flush=True)


# Hulls from tables

def longitudinals(table, inset=0.0, n=33):
    """Table columns: x, keel z, then y and z of each longitudinal up to the sheer, in m. Returns
    point lists in mm.
    """
    t = np.asarray(table, float)
    q = np.linspace(t[0, 0] + 2 * inset, t[-1, 0] - 2.5 * inset, n)
    out = [np.stack([q, 0 * q, pchip(t[:, 0], t[:, 1], q) + inset], 1)]
    for j in range(2, t.shape[1], 2):
        out.append(
            np.stack(
                [
                    q,
                    np.maximum(pchip(t[:, 0], t[:, j], q) - inset, 0.012),
                    pchip(t[:, 0], t[:, j + 1], q) + (
                        inset if j < t.shape[1] - 2 else 0.02 * bool(inset)
                    ),
                ],
                1,
            )
        )
    return [p * 1000 for p in out]


def loft(rails):
    """Closed solid between longitudinals on the port side and their mirror images."""

    def curve(p):
        b = Part.BSplineCurve()
        b.interpolate([V(*q) for q in p])
        return b.toShape()

    port = [curve(p) for p in rails]
    keel = abs(rails[0][:, 1]).max() < 1e-6
    star = (
        [port[0]] + [curve(p * (1, -1, 1)) for p in rails[1:]]
        if keel
        else [curve(p * (1, -1, 1)) for p in rails]
    )
    faces = [Part.makeRuledSurface(a, b) for a, b in zip(port, port[1:])] + [
        Part.makeRuledSurface(a, b) for a, b in zip(star, star[1:])
    ]
    faces.append(Part.makeRuledSurface(port[-1], star[-1]))
    if not keel:
        faces.append(Part.makeRuledSurface(port[0], star[0]))
    for i in (0, -1):
        ring_ = [V(*p[i]) for p in rails] + [
            V(*(p[i] * (1, -1, 1))) for p in (rails[1:] if keel else rails)[::-1]
        ]
        faces.append(
            Part.makeFilledFace(Part.makePolygon(ring_ + ring_[:1]).Edges)
            if len(ring_) > 4
            else Part.Face(Part.makePolygon(ring_ + ring_[:1]))
        )
    shell = Part.makeShell(faces)
    shell.sewShape(0.05)
    s = Part.makeSolid(shell.Shells[0] if shell.Shells else shell)
    return s if s.Volume > 0 else s.reversed()


def rail(p, d, lift=0, out=0):
    """Rubbing strake along a longitudinal, both sides."""
    q = p[::4] + np.array([0, out, lift])
    return many(tube(q, d, 200), tube(q * (1, -1, 1), d, 200))


def name_on_side(word, lo, hi, x0, height, f=0.5, stand=6):
    """Letters one by one on the strake between two longitudinals, starting at x0 towards the bow
    on starboard.
    """
    out, (where, long_), pitch = [], spacing(word, height), height
    for s in (-1, 1):
        for q, ch in zip(where, word):
            if ch == " ":
                continue
            x = x0 + (q if s < 0 else long_ - q)

            def at_(p, q):
                return np.array(
                    [q, np.interp(q, p[:, 0], p[:, 1]), np.interp(q, p[:, 0], p[:, 2])]
                )

            a0 = at_(lo, x - pitch / 3)
            a1 = at_(lo, x + pitch / 3)
            b0 = at_(hi, x - pitch / 3)
            b1 = at_(hi, x + pitch / 3)
            mid = (a0 + a1) / 2 * (1 - f) + (b0 + b1) / 2 * f
            fwd, up = (a1 - a0) * (1 - f) + (b1 - b0) * f, (b0 + b1 - a0 - a1)
            fwd, up = fwd / np.linalg.norm(fwd), up / np.linalg.norm(up)
            nrm = np.cross(up, fwd)
            m = np.array([1, s, 1])
            out.append(
                text(
                    ch,
                    height,
                    frame((mid + nrm * np.sign(nrm[1]) * stand) * m, fwd * m * -s, up * m),
                    8,
                )
            )
    return many(*out)


# People and small things

def person(p, facing=0, shirt=SKY, trousers=NAVY, seated=False, hat=True):
    """Simple figure, 1.65 m (k). p = place of the feet (standing) or the seat."""
    pl = App.Placement(V(*p), App.Rotation(Z, facing))
    h = 0 if seated else 800
    legs = (
        (
            [cyl((0, s * 90, 60), X, 130, 420) for s in (-1, 1)] + [
                cyl((400, s * 90, 80), (0.15, 0, -1), 105, 430) for s in (-1, 1)
            ]
        )
        if seated
        else [cyl((0, s * 95, 0), Z, 140, 810) for s in (-1, 1)]
    )
    body = rbox(-115, -190, h, 115, 190, h + 560, 90)
    arms = many(
        *[
            tube([(0, s * 215, h + 510), (60, s * 260, h + 280), (270, s * 190, h + 190)], 85, 60)
            for s in (-1, 1)
        ],
    )
    head = many(cyl((0, 0, h + 540), Z, 110, 90), Part.makeSphere(108, V(0, 0, h + 700)))
    out = [
        ("Legs", "Celana", many(*legs), trousers),
        ("Body", "Baju", body, shirt),
        ("Skin", "Lengan dan kepala", many(arms, head), SKIN_TONE),
    ]
    if hat:
        out.append(("Hat", "Caping", cone((0, 0, h + 740), Z, 470, 30, 150), BAMBOO))
    return [(k, lab, placed(s, pl), col) for k, lab, s, col in out]


def tyre(p, axis, d=620, w=170):
    return Part.makeTorus((d - w) / 2, w / 2, V(*p), V(*axis))


def merge(prefix, parts):
    return [(prefix + k, lab, s, col, *r) for k, lab, s, col, *r in parts]


# Vessels
PERAHU = [  # x      keel    bilge y, z     side y, z      sheer y, z
    [-5.70, 0.30, 0.05, 0.42, 0.12, 0.70, 0.20, 1.22],
    [-4.90, -0.45, 0.42, -0.28, 0.76, 0.10, 0.96, 0.95],
    [-3.00, -0.71, 0.86, -0.52, 1.26, -0.03, 1.43, 0.72],
    [-1.00, -0.75, 1.05, -0.58, 1.45, -0.08, 1.56, 0.65],
    [1.00, -0.75, 1.04, -0.58, 1.44, -0.08, 1.56, 0.67],
    [3.00, -0.70, 0.78, -0.49, 1.17, 0.00, 1.36, 0.86],
    [4.40, -0.45, 0.38, -0.20, 0.68, 0.22, 0.88, 1.13],
    [5.20, 0.10, 0.13, 0.30, 0.30, 0.68, 0.44, 1.38],
    [5.72, 0.98, 0.03, 1.08, 0.06, 1.30, 0.09, 1.62]]


def perahu():
    r, inner = longitudinals(PERAHU), loft(longitudinals(PERAHU, 0.07))
    well = inner.common(box(-4700, -2000, 300, 4300, 2000, 3000))
    low, top = loft(r[:3]), loft(r[2:])
    out = [
        ("Bottom", "Lambung bawah", low.cut(box(-6000, -2000, -30, 6000, 2000, 2000)), ANTIFOUL),
        ("Side", "Lambung", low.common(box(-6000, -2000, -30, 6000, 2000, 2000)).cut(well), CREAM),
        ("Strake", "Papan samping", top.cut(well), TEAL),
        ("Rails", "Lis lambung", many(rail(r[3], 90, 20), rail(r[2], 60)), YELLOW),
    ]
    stem = prism(
        [(5560, 700), (5800, 1500), (6020, 2250), (5900, 2290), (5700, 1750), (5380, 1350)],
        130,
        frame((0, 65, 0), X, Z),
    )
    stern = prism(
        [(-5600, 500), (-5760, 1150), (-5900, 1750), (-5780, 1790), (-5560, 1300), (-5300, 1000)],
        120,
        frame((0, 60, 0), X, Z),
    )
    out.append(
        (
            "Stem",
            "Linggi",
            many(
                stem,
                stern,
                prism(
                    [(-5650, 250), (-5150, -350), (-5150, -800), (-5800, -800), (-5900, 300)],
                    60,
                    frame((0, 30, 0), X, Z),
                ),
            ),
            RED,
        )
    )
    posts = [
        cyl((x, s * 1330, 640), Z, 75, 1540)
        for x in (-3300, -1900, -500, 900, 2200)
        for s in (-1, 1)
    ]
    out.append(("Posts", "Tiang atap", many(*posts), WHITE))
    arc = [(y, 2300 - 110 * (y / 1550) ** 2) for y in range(-1550, 1551, 310)]
    roof = side(arc + [(y, z - 45) for y, z in arc[::-1]], -3650, 2550)
    trim = many(
        *[
            side(
                [(s * 1550, 2050), (s * 1600, 2050), (s * 1600, 2230), (s * 1550, 2230)],
                -3700,
                2600,
            )
            for s in (-1, 1)
        ],
        *[box(x, -1600, 2050, x + 45, 1600, 2235) for x in (-3700, 2555)],
    )
    out += [("Roof", "Atap", roof, SKY), ("Trim", "Lis atap", trim, WHITE)]
    house = rbox(-3550, -720, 280, -2450, 720, 2160, 60).cut(
        rbox(-3490, -660, 340, -2510, 660, 2100, 40)
    )
    holes = many(
        box(-2520, -560, 1250, -2400, -60, 1850),
        box(-2520, 60, 1250, -2400, 560, 1850),
        box(-3300, -800, 1250, -2700, 800, 1850),
    )
    out += [
        ("House", "Ruang kemudi", house.cut(holes), CREAM),
        (
            "Glass",
            "Kaca kemudi",
            many(box(-2470, -560, 1250, -2462, -60, 1850), box(-2470, 60, 1250, -2462, 560, 1850)),
            WINDOW,
        ),
    ]
    out.append(
        (
            "Benches",
            "Bangku",
            many(
                *[box(-2300, s * 1080 - 170, 640, 2300, s * 1080 + 170, 690) for s in (-1, 1)],
                *[
                    box(x, s * 1080 - 150, 300, x + 60, s * 1080 + 150, 640)
                    for x in (-2200, 0, 2200)
                    for s in (-1, 1)
                ],
            ),
            WOOD,
        )
    )
    fore = prism([(2700, -1120), (2700, 1120), (4200, 640), (4200, -640)], 40, at(0, 0, 700))
    out.append(("Foredeck", "Geladak depan", fore, WOOD))
    out.append(
        (
            "Exhaust",
            "Knalpot",
            many(
                tube([(-3900, -350, 300), (-3900, -350, 2550), (-4150, -350, 2700)], 90, 150),
                cyl((-3900, -350, 1500), Z, 200, 520),
            ),
            DARK,
        )
    )
    out.append(
        (
            "Tyres",
            "Ban dapra",
            many(
                *[
                    tyre((x, s * (np.interp(x, r[3][:, 0], r[3][:, 1]) + 70), 330), (0, 1, 0))
                    for x in (-3000, -600, 3700)
                    for s in (-1, 1)
                ],
            ),
            RUBBER,
        )
    )
    out.append(
        (
            "Crates",
            "Keranjang ikan",
            many(
                rbox(1100, -420, 300, 1750, 60, 640, 30),
                rbox(1150, 120, 300, 1800, 600, 640, 30),
                rbox(1120, -350, 645, 1770, 130, 985, 30),
            ),
            BLUE,
        )
    )
    out.append(
        (
            "Drums",
            "Jeriken",
            many(
                *[
                    rbox(-1700 + 330 * i, -230, 300, -1420 + 330 * i, 160, 780, 50)
                    for i in range(4)
                ],
            ),
            YELLOW,
        )
    )
    out.append(
        (
            "Net",
            "Jaring",
            fuse(
                *[
                    Part.makeSphere(q, V(*p))
                    for q, p in (
                        (330, (3300, 0, 850)), (260, (3600, 250, 830)), (280, (3000, -300, 830))
                    )
                ],
            ).common(box(2000, -2000, 742, 5000, 2000, 2000)),
            (0.10, 0.42, 0.30),
        )
    )
    pole = cyl((-4700, 0, 900), Z, 45, 2100)
    out += [
        ("Pole", "Tiang bendera", pole, WHITE),
        ("FlagRed", "Bendera merah", box(-5450, -4, 2700, -4722, 4, 2950), RED),
        ("FlagWhite", "Bendera putih", box(-5450, -4, 2450, -4722, 4, 2700), WHITE),
    ]
    out.append(
        (
            "Lamp",
            "Lampu tiang",
            many(cyl((2300, 0, 2280), Z, 40, 700), cyl((2300, 0, 2980), Z, 110, 130)),
            WHITE,
        )
    )
    out.append(("Name", "Nama perahu", name_on_side("SUMBER REJEKI", r[2], r[3], 50, 230), WHITE))
    out += (
        merge("Helmsman", person((-3000, 0, 340), 0, RED, NAVY))
        + merge("PassengerA", person((-900, 1080, 690), -90, YELLOW, DARK, True, False))
        + merge("PassengerB", person((600, -1080, 690), 90, GREEN, NAVY, True, False))
    )
    out += merge("Fisher", person((3650, -380, 740), 25, ORANGE, DARK))
    return out


JUKUNG = [  # x     keel    bilge y, z     sheer y, z
    [-3.05, 0.42, 0.03, 0.50, 0.05, 0.72],
    [-2.50, -0.02, 0.17, 0.08, 0.23, 0.50],
    [-1.40, -0.20, 0.25, -0.05, 0.31, 0.39],
    [0.00, -0.22, 0.27, -0.07, 0.33, 0.37],
    [1.40, -0.19, 0.24, -0.04, 0.30, 0.41],
    [2.40, 0.02, 0.14, 0.14, 0.21, 0.56],
    [2.90, 0.40, 0.05, 0.50, 0.09, 0.80],
    [3.12, 0.80, 0.02, 0.88, 0.04, 1.08]]


def jukung():
    r, inner = longitudinals(JUKUNG), loft(longitudinals(JUKUNG, 0.03))
    well = inner.common(box(-2350, -500, 60, 2250, 500, 2000))
    low, top = loft(r[:2]), loft(r[1:])
    out = [
        ("Hull", "Lambung", low.cut(well), WHITE),
        ("Strake", "Papan atas", top.cut(well), SKY),
        ("Rails", "Lis", rail(r[2], 40, 8), RED),
    ]
    horn = prism(
        [(3000, 620), (3130, 1050), (3080, 1500), (3190, 1480), (3270, 1050), (3150, 700)],
        60,
        frame((0, 30, 0), X, Z),
    )
    out.append(
        (
            "Horn",
            "Haluan",
            many(
                horn,
                prism(
                    [
                        (-2950, 520), (-3120, 860), (-3080, 1150), (-3180, 1130), (-3250, 850),
                        (-3090, 500),
                    ],
                    50,
                    frame((0, 25, 0), X, Z),
                ),
            ),
            RED,
        )
    )
    arms = [
        tube(
            [
                (x, -1780, 40), (x, -1420, 500), (x, -500, 590), (x, 500, 590), (x, 1420, 500),
                (x, 1780, 40),
            ],
            75,
            350,
        )
        for x in (-1250, 1250)
    ]
    floats = [
        tube([(-2500, s * 1780, 20), (1500, s * 1780, 20), (2350, s * 1780, 210)], 125, 1200)
        for s in (-1, 1)
    ]
    out += [
        ("Arms", "Bayungan bambu", many(*arms), BAMBOO),
        ("Floats", "Cadik bambu", many(*floats), (0.88, 0.76, 0.46)),
        (
            "Ties",
            "Ikatan",
            many(
                *[
                    cyl((x + e, s * 1780, 20), X, 142, 90)
                    for x in (-1250, 1250)
                    for e in (-45,)
                    for s in (-1, 1)
                ],
            ),
            BLACK,
        ),
    ]
    out.append(
        (
            "Motor",
            "Motor tempel",
            many(
                rbox(-2520, 150, 520, -2100, 400, 830, 60),
                cyl((-2500, 275, 640), (-1, 0, -0.42), 60, 1500),
            ),
            DARK,
        )
    )
    out.append(
        (
            "Seat",
            "Papan duduk",
            many(box(-1700, -290, 330, -1400, 290, 360), box(300, -290, 340, 600, 290, 370)),
            WOOD,
        )
    )
    out.append(("Box", "Boks ikan", rbox(-500, -230, 60, 150, 230, 470, 40), ORANGE))
    out.append(
        (
            "Pole",
            "Joran dan bendera",
            many(cyl((700, 120, 370), (0.35, 0.5, 1), 28, 2600), cyl((1900, 0, 350), Z, 34, 1900)),
            BAMBOO,
        )
    )
    out.append(
        (
            "Flag",
            "Bendera",
            prism([(1920, 2230), (1920, 1850), (1450, 2040)], 6, frame((0, 3, 0), X, Z)),
            YELLOW,
        )
    )
    return out + merge("Fisher", person((-1600, 0, 360), 0, RED, NAVY, True))


TUNDA = [  # x      keel    bilge y, z     chine y, z     sheer y, z
    [-10.90, -0.60, 1.60, -0.45, 2.60, 0.20, 2.95, 1.55],
    [-9.00, -1.80, 2.10, -1.35, 3.05, -0.25, 3.35, 1.50],
    [-5.00, -2.55, 2.50, -2.05, 3.35, -0.60, 3.50, 1.45],
    [0.00, -2.60, 2.60, -2.15, 3.42, -0.65, 3.50, 1.60],
    [5.00, -2.50, 2.10, -1.95, 3.05, -0.35, 3.42, 2.15],
    [8.00, -2.10, 1.05, -1.40, 2.05, 0.25, 2.75, 2.75],
    [10.00, -1.00, 0.32, -0.40, 0.95, 1.00, 1.60, 3.20],
    [10.95, 1.20, 0.08, 1.40, 0.35, 2.10, 0.65, 3.42]]


def tunda():
    r, inner = longitudinals(TUNDA), loft(longitudinals(TUNDA, 0.10))
    deck = inner.common(
        box(-10600, -4000, 700, 3500, 4000, 9000).fuse(box(3500, -4000, 1500, 10600, 4000, 9000))
    )
    hull = loft(r[:3]).fuse(loft(r[2:])).removeSplitter()
    water = box(-12000, -5000, 60, 12000, 5000, 9000)
    out = [
        ("Bottom", "Lambung bawah", hull.cut(water), ANTIFOUL),
        ("Hull", "Lambung", hull.common(water).cut(deck), (0.07, 0.08, 0.10)),
        ("Rails", "Lis lambung", rail(r[3], 140, 0, 40), RUBBER),
    ]
    out.append(
        (
            "Deck",
            "Geladak",
            many(
                prism(
                    [
                        (-10300, -2700), (-10300, 2700), (-5000, 3250), (0, 3270), (3480, 3180),
                        (3480, -3180), (0, -3270), (-5000, -3250),
                    ],
                    20,
                    at(0, 0, 705),
                ),
                prism(
                    [
                        (3520, -3120), (3520, 3120), (7600, 2350), (9300, 1300), (9300, -1300),
                        (7600, -2350),
                    ],
                    20,
                    at(0, 0, 1505),
                ),
            ),
            (0.20, 0.38, 0.30),
        )
    )
    house = rbox(-3200, -2300, 700, 4600, 2300, 3700, 250)
    bridge = rbox(-300, -1900, 3700, 4100, 1900, 6000, 300)
    ports = many(
        *[
            cyl((x, s * 2300, 2700), (0, s, 0), 420, 25)
            for x in (-2200, -900, 400, 1700, 3000)
            for s in (-1, 1)
        ],
    )
    band = rbox(-320, -1920, 4750, 4120, 1920, 5550, 300).cut(
        rbox(-290, -1890, 4600, 4090, 1890, 5700, 290)
    )
    posts = many(
        *[
            box(x - 40, -1935, 4740, x + 40, 1935, 5560).cut(
                rbox(-290, -1890, 4600, 4090, 1890, 5700, 290)
            )
            for x in (600, 1500, 2400, 3300)
        ],
        *[
            box(-335, y - 40, 4740, 4135, y + 40, 5560).cut(
                rbox(-290, -1890, 4600, 4090, 1890, 5700, 290)
            )
            for y in (-1000, 0, 1000)
        ],
    )
    out += [
        ("House", "Rumah geladak", house, WHITE),
        ("Bridge", "Anjungan kemudi", bridge, WHITE),
        ("Windows", "Kaca", many(band, ports), WINDOW),
        ("Frames", "Rangka kaca", posts, WHITE),
        (
            "Doors",
            "Pintu",
            many(*[rbox(-3225, y - 380, 760, -3195, y + 380, 2600, 60, X) for y in (-1100, 1100)]),
            GREY,
        ),
    ]
    out.append(
        (
            "Roof",
            "Atap kemudi",
            many(
                rbox(-500, -2050, 6000, 4300, 2050, 6120, 250),
                rbox(-3300, -2400, 3700, 4700, 2400, 3800, 250),
            ),
            ORANGE,
        )
    )
    out.append(
        (
            "Funnels",
            "Cerobong",
            many(
                *[
                    rbox(-2600, s * 1500 - 420, 3800, -1500, s * 1500 + 420, 6200, 180)
                    for s in (-1, 1)
                ],
            ),
            ORANGE,
        )
    )
    out.append(
        (
            "Tops",
            "Ujung cerobong",
            many(
                *[
                    rbox(-2620, s * 1500 - 440, 5700, -1480, s * 1500 + 440, 6230, 180)
                    for s in (-1, 1)
                ],
                *[cyl((-2050, s * 1500, 6200), (-0.3, 0, 1), 260, 600) for s in (-1, 1)],
            ),
            BLACK,
        )
    )
    mast = many(
        cyl((700, 0, 6100), Z, 180, 3600),
        cyl((700, -1100, 8300), Y, 80, 2200),
        cyl((700, -700, 9200), Y, 70, 1400),
        rbox(1000, -650, 7300, 1160, 650, 7430, 40),
        cyl((900, 0, 7000), Z, 260, 300),
        *[cyl((700, y, 9250), Z, 130, 180) for y in (-650, 0, 650)],
    )
    out.append(("Mast", "Tiang dan radar", mast, WHITE))
    winch = many(
        cyl((-5900, -1100, 1350), Y, 900, 2200),
        *[cyl((-5900, y, 1350), Y, 1500, 90) for y in (-1190, 1100)],
        box(-6600, -1300, 720, -5200, 1300, 950),
        cyl((-8400, -500, 720), Z, 300, 1000),
        cyl((-8400, 500, 720), Z, 300, 1000),
        cyl((-8400, -800, 1450), Y, 220, 1600),
    )
    out.append(("Winch", "Derek tarik", winch, YELLOW))
    xs = (-9200, -7300, -5400, -3500, -1600, 300, 2200, 4100)
    out.append(
        (
            "Tyres",
            "Ban dapra",
            many(
                *[
                    tyre(
                        (
                            x,
                            s * (np.interp(x, r[3][:, 0], r[3][:, 1]) + 110),
                            np.interp(x, r[3][:, 0], r[3][:, 2]) - 750,
                        ),
                        (0, 1, 0),
                        1050,
                        260,
                    )
                    for x in xs
                    for s in (-1, 1)
                ],
            ),
            RUBBER,
        )
    )
    out.append(
        (
            "Bow",
            "Bantalan haluan",
            many(
                *[
                    tyre((10650 + 180 * k, y, 2350 + 420 * k), (1, 0, 0.35), 900, 300)
                    for k in (0, 1)
                    for y in (-420, 420)
                ],
            ),
            RUBBER,
        )
    )
    railing = (
        [cyl((x, s * 2250, 3800), Z, 50, 950) for x in range(-3100, 0, 700) for s in (-1, 1)]
        + [cyl((-3100, s * 2250, z), X, 45, 2800) for z in (4270, 4750) for s in (-1, 1)]
    )
    out.append(("Railing", "Pagar", many(*railing), WHITE))
    out.append(
        (
            "Rafts",
            "Rakit penolong",
            many(*[cyl((-1000, s * 1500 - 250, 4100), Y, 560, 500) for s in (-1, 1)]),
            WHITE,
        )
    )
    out.append(
        (
            "Name",
            "Nama kapal",
            name_on_side("TB PATRA", r[2], r[3], 4950, 560, 0.62, stand=12),
            WHITE,
        )
    )
    return out + merge("Deckhand", person((-7300, -900, 730), 120, ORANGE, NAVY, False, False))


def lantern_buoy(colour, can):
    """Lateral buoy of IALA region A, the system used in Indonesia: red can to port, green cone to
    starboard. Float 2.2 m (k).
    """
    float_ = many(
        cyl((0, 0, -350), Z, 2200, 850),
        cone((0, 0, 500), Z, 2200, 1500, 220),
        cone((0, 0, -700), Z, 1300, 2200, 350),
    )
    legs = [
        tube(
            [
                (620 * math.cos(a), 620 * math.sin(a), 700),
                (330 * math.cos(a), 330 * math.sin(a), 3000),
            ],
            80,
        )
        for a in (math.radians(45 + 90 * k) for k in range(4))
    ]
    marks = [
        placed(
            prism(
                [(-430, 1150), (430, 1150), (330, 2500), (-330, 2500)], 16, frame((0, 8, 0), X, Z)
            ),
            at().multiply(App.Placement(V(), App.Rotation(Z, a))),
        )
        for a in (45, 135)
    ]
    top = cyl((0, 0, 3560), Z, 620, 560) if can else cone((0, 0, 3560), Z, 680, 10, 640)
    solar = [
        placed(
            rbox(-240, -190, -12, 240, 190, 12, 20),
            App.Placement(
                V(450 * math.cos(a), 450 * math.sin(a), 2800),
                App.Rotation(Z, math.degrees(a)) * App.Rotation(Y, 62),
            ),
        )
        for a in (0, math.pi / 2, math.pi, 1.5 * math.pi)
    ]
    return [
        ("Float", "Badan pelampung", float_, colour),
        ("Fender", "Karet keliling", Part.makeTorus(1100, 90, V(0, 0, 330), Z), RUBBER),
        ("Legs", "Rangka menara", many(*legs, cyl((0, 0, 3000), Z, 760, 60)), colour),
        ("Marks", "Papan siang", many(*marks), colour),
        ("Top", "Tanda puncak", top, colour),
        (
            "Pole",
            "Tiang puncak",
            many(
                cyl((0, 0, 3300), Z, 70, 300),
                *[cyl((160 * k, 0, 3060), Z, 40, 520) for k in (-1, 1)],
            ),
            ZINC,
        ),
        (
            "Lamp",
            "Lampu suar",
            many(cyl((0, 0, 3060), Z, 230, 90), cyl((0, 0, 3150), Z, 190, 190)),
            (0.95, 0.97, 0.98),
        ),
        ("Solar", "Panel surya", many(*solar), NAVY),
        (
            "Tail",
            "Pemberat",
            many(cyl((0, 0, -2200), Z, 320, 1500), cyl((0, 0, -2500), Z, 900, 300)),
            DARK,
        ),
        (
            "Number",
            "Nomor",
            many(
                *[
                    text(
                        "3" if can else "4",
                        420,
                        App.Placement(
                            V(0, 0, 1750), App.Rotation(Z, a)
                        ).multiply(frame((0, 10, 0), (-1, 0, 0), Z)),
                        6,
                    )
                    for a in (45, 225)
                ],
            ),
            WHITE,
        ),
    ]


def mooring_buoy():
    """Orange cylindrical mooring buoy, 1.2 m (k)."""
    body = cyl((0, 0, -420), Z, 1200, 1000)
    body = body.makeFillet(
        140, [e for e in body.Edges if e.Length > 1000 and len(e.Vertexes) == 1]
    )
    return [
        ("Body", "Badan pelampung", body, (0.98, 0.33, 0.02)),
        ("Band", "Pita putih", ring((0, 0, 260), Z, 1212, 1190, 130), WHITE),
        (
            "Eye",
            "Mata tambat",
            many(Part.makeTorus(110, 26, V(0, 0, 700), Y), cyl((0, 0, 575), Z, 220, 40)),
            STEEL,
        ),
        ("Chain", "Rantai", cyl((0, 0, -1400), Z, 60, 1000), DARK),
    ]


def platform():
    """Small four-legged wellhead platform like those in the Madura Strait, 14 m between the legs,
    deck at +11 m (k).
    """

    # half distance at height z, batter 1:12.5
    def leg(z):
        return 7000 + (6000 - z) * 0.08

    corner = [(1, 1), (-1, 1), (-1, -1), (1, -1)]

    def p(k, z):
        return (corner[k % 4][0] * leg(z), corner[k % 4][1] * leg(z), z)

    legs = [tube([p(k, -8000), p(k, 9600)], 900) for k in range(4)]
    brace = (
        [tube([p(k, z), p(k + 1, z)], 450) for k in range(4) for z in (-1500, 4500)]
        + [tube([p(k, -7500), p(k + 1, -1500)], 400) for k in range(4)]
        + [tube([p(k + 1, -1500), p(k, 4500)], 400) for k in range(4)]
        + [tube([p(k, 4500), p(k + 1, 9500)], 380) for k in range(4)]
    )
    decks = [box(-9000, -9000, z, 9000, 9000, z + 350) for z in (9600, 14600)]
    posts = [
        box(sx * 7000 - 250, sy * 7000 - 250, 9950, sx * 7000 + 250, sy * 7000 + 250, 14600)
        for sx, sy in corner
    ]
    rails = [
        box(x0, y0, z + 1050, x1, y1, z + 1110)
        for z in (9950, 14950)
        for x0, y0, x1, y1 in (
            (-9000, -9000, 9000, -8940), (-9000, 8940, 9000, 9000), (-9000, -9000, -8940, 9000),
            (8940, -9000, 9000, 9000),
        )
    ]
    rails += (
        [
            box(x - 30, y - 30, z, x + 30, y + 30, z + 1100)
            for z in (9950, 14950)
            for x in range(-8970, 9000, 2990)
            for y in (-8970, 8970)
        ]
        + [
            box(x - 30, y - 30, z, x + 30, y + 30, z + 1100)
            for z in (9950, 14950)
            for y in range(-5980, 8000, 2990)
            for x in (-8970, 8970)
        ]
    )
    landing = [box(-3500, -9700, 1200, 3500, -8000, 1450)] + [
        cyl((x, -9500, -1200), Z, 500, 3300) for x in (-3000, 0, 3000)
    ]
    wells = (
        [cyl((x, y, 9950), Z, 700, 2600) for x in (-3000, -1000, 1000) for y in (-1500, 1500)]
        + [cyl((x, y, -8000), Z, 600, 17600) for x in (-3000, -1000, 1000) for y in (-1500, 1500)]
    )
    crane = [
        cyl((7000, -6500, 14950), Z, 1300, 3500),
        tube([(7000, -6500, 18300), (17500, -11500, 23500)], 500),
    ]
    flare = [
        tube([(-8500, 8500, 14900), (-19000, 17500, 25500)], 420),
        tube([(-6500, 8800, 14900), (-19000, 17500, 25500)], 260),
        tube([(-8800, 6500, 14900), (-19000, 17500, 25500)], 260),
    ]
    return [
        ("Legs", "Kaki jaket", many(*legs, *brace), YELLOW),
        ("Decks", "Geladak", many(*decks, *posts), GREY),
        ("Rails", "Pagar", many(*rails), YELLOW),
        ("Landing", "Dermaga perahu", many(*landing), DARK),
        ("Wells", "Kepala sumur", many(*wells), GREEN),
        ("House", "Ruang kendali", rbox(-7500, 1500, 14950, 500, 7500, 18300, 300), WHITE),
        (
            "Windows",
            "Jendela",
            many(
                *[
                    box(-6600 + 2200 * k, 1470, 16400, -5400 + 2200 * k, 1510, 17400)
                    for k in range(3)
                ],
            ),
            WINDOW,
        ),
        ("Crane", "Derek", many(*crane), ORANGE),
        ("Flare", "Cerobong suar", many(*flare), STEEL),
        (
            "Tanks",
            "Tangki",
            many(cyl((4500, 1500, 16100), X, 2000, 3800), cyl((4500, 4300, 16100), X, 2000, 3800)),
            WHITE,
        ),
    ]


VESSELS = {
    "perahu": perahu,
    "jukung": jukung,
    "tunda": tunda,
    "pelampung_merah": lambda: lantern_buoy((0.80, 0.04, 0.05), True),
    "pelampung_hijau": lambda: lantern_buoy((0.02, 0.45, 0.17), False),
    "pelampung_tambat": mooring_buoy,
    "anjungan": platform,
}


def pictures(doc, made):
    from PIL import Image, ImageChops
    (HERE / "png").mkdir(exist_ok=True)
    view = Gui.getDocument(doc.Name).activeView()
    for name in VESSELS:
        for n, objs in made.items():
            for o in objs:
                o.ViewObject.Visibility = n == name
        view.setCameraType("Perspective")
        z = V(1, -1.1, 0.42).normalize()
        x = Z.cross(z).normalize()
        view.setCameraOrientation(App.Rotation(x, z.cross(x), z, "ZXY").Q)
        view.fitAll()
        path = str(HERE / "png" / f"halangan_{name}.png")
        view.saveImage(path, 1500, 1100, "White")
        im = Image.open(path).convert("RGB")
        x0, y0, x1, y1 = ImageChops.difference(im, Image.new("RGB", im.size, "white")).getbbox()
        im.crop(
            (max(0, x0 - 20), max(0, y0 - 20), min(im.width, x1 + 20), min(im.height, y1 + 20))
        ).save(path)
    for objs in made.values():
        for o in objs:
            o.ViewObject.Visibility = True


def main():
    App.ParamGet("User parameter:BaseApp/Preferences/View").SetBool("ShowNaviCube", False)
    doc, made = App.newDocument("halangan"), collections.defaultdict(list)
    doc.License, doc.LicenseURL = "MIT", "https://opensource.org/license/mit"
    for name, build in VESSELS.items():
        grp = doc.addObject("App::Part", name)
        grp.Label, grp.Placement = LABEL[name], at(*LAYOUT[name])
        bad = []
        for key, lab, shape, colour, *alpha in build():
            f = doc.addObject("Part::Feature", f"{name}_{key}")
            f.Label, f.Shape = f"{lab} ({LABEL[name]})", shape
            f.ViewObject.ShapeColor, f.ViewObject.DisplayMode = colour, "Shaded"
            f.ViewObject.Transparency = alpha[0] if alpha else 0
            grp.addObject(f)
            made[name].append(f)
            if not shape.isValid() or shape.Volume <= 0:
                bad.append(key)
        b = App.BoundBox()
        for f in made[name]:
            b.add(f.Shape.BoundBox)
        log(
            f"{name}: {len(made[name])} parts, {b.XLength / 1000:.2f} x {b.YLength / 1000:.2f} m, "
            f"z {b.ZMin / 1000:.2f} to {b.ZMax / 1000:.2f} m, invalid:",
            bad or "none",
        )
    doc.recompute()
    if "nopictures" not in os.environ.get("CAD", ""):
        pictures(doc, made)
    Gui.getDocument(doc.Name).activeView().viewIsometric()
    Gui.getDocument(doc.Name).activeView().fitAll()
    doc.saveAs(str(HERE / "halangan.FCStd"))
    log("saved")


if __name__ in ("__main__", "vessels"):
    code = 0
    try:
        main()
    except BaseException:
        log(traceback.format_exc())
        code = 1
    LOG.close()
    sys.stdout.flush()
    os._exit(code)
