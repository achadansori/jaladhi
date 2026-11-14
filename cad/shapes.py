"""Shape helpers and colours for the CAD scripts. Units mm."""

import math

import FreeCAD as App
import Part

V = App.Vector
X, Y, Z = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

ALU = (0.78, 0.80, 0.82)
STEEL = (0.56, 0.59, 0.62)
ZINC = (0.70, 0.72, 0.73)
CHROME = (0.86, 0.87, 0.89)
DARK, BLACK, RUBBER = (0.27, 0.28, 0.30), (0.11, 0.11, 0.12), (0.07, 0.08, 0.08)
WHITE, GREY, PANEL = (0.92, 0.92, 0.90), (0.62, 0.64, 0.65), (0.80, 0.80, 0.77)
BLUE, RED, GREEN = (0.08, 0.25, 0.56), (0.78, 0.07, 0.07), (0.06, 0.52, 0.22)
YELLOW = (0.96, 0.76, 0.06)
ORANGE = (0.93, 0.42, 0.05)
BRASS = (0.80, 0.64, 0.25)
COPPER = (0.78, 0.45, 0.24)
GLASS = (0.75, 0.86, 0.92)


# Solids

def box(x0, y0, z0, x1, y1, z1):
    (x0, x1), (y0, y1), (z0, z1) = sorted((x0, x1)), sorted((y0, y1)), sorted((z0, z1))
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def along(shape, axis):
    """Straight edges parallel to the axis."""
    out = []
    for e in shape.Edges:
        if len(e.Vertexes) == 2:
            d = e.Vertexes[1].Point - e.Vertexes[0].Point
            if d.Length > 1e-6 and abs(abs(d.normalize().dot(axis)) - 1) < 1e-6:
                out.append(e)
    return out


def rbox(x0, y0, z0, x1, y1, z1, r, axis=Z):
    """Box whose four edges along the axis are rounded."""
    b = box(x0, y0, z0, x1, y1, z1)
    return b.makeFillet(r, along(b, axis))


def cyl(p, axis, d, h):
    return Part.makeCylinder(d / 2, h, V(*p), V(*axis))


def cone(p, axis, d0, d1, h):
    return Part.makeCone(d0 / 2, d1 / 2, h, V(*p), V(*axis))


def ring(p, axis, d, hole, h):
    return cyl(p, axis, d, h).cut(cyl(p, axis, hole, h))


def fuse(*s):
    return s[0].multiFuse(list(s[1:])).removeSplitter()


def many(*s):
    """Several solids that stay separate, as one shape."""
    return Part.makeCompound([q for a in s for q in (a if isinstance(a, (list, tuple)) else [a])])


def frame(origin, x, y):
    """Placement whose local x and y axes point along the given directions."""
    x, y = V(*x).normalize(), V(*y).normalize()
    return App.Placement(V(*origin), App.Rotation(x, y, x.cross(y), "ZXY"))


def at(x=0, y=0, z=0):
    return App.Placement(V(x, y, z), App.Rotation())


def turn(axis, angle, p=(0, 0, 0)):
    """Rotation about a line through p."""
    return App.Placement(V(), App.Rotation(V(*axis), angle), V(*p))


def placed(shape, pl):
    s = shape.copy()
    s.Placement = pl.multiply(s.Placement)
    return s


def prism(points, h, pl=None):
    """Polygon in the local xy plane, extruded along local z."""
    p = [V(a, b, 0) for a, b in points]
    s = Part.Face(Part.makePolygon(p + p[:1])).extrude(V(0, 0, h))
    return placed(s, pl) if pl else s


def side(points, x0, x1):
    """Side view (y, z) of a part, extruded from x0 to x1."""
    return prism(points, x1 - x0, frame((x0, 0, 0), Y, Z))


def hexa(p, axis, af, h):
    r = af / math.sqrt(3)
    s = prism(
        [
            (r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i)))
            for i in range(6)
        ],
        h,
    )
    return placed(s, App.Placement(V(*p), App.Rotation(Z, V(*axis))))


def tube(points, d, r=None):
    """Cable or hose through the points, bent with radius r (3 d when not given, less where there
    is no room).
    """
    p = [V(*q) for q in points]
    r = r or 3 * d
    legs = [(b - a).Length for a, b in zip(p, p[1:])]
    edges, last = [], p[0]
    for i in range(1, len(p) - 1):
        u, w = (p[i - 1] - p[i]).normalize(), (p[i + 1] - p[i]).normalize()
        half = u.getAngle(w) / 2
        if half > math.pi / 2 - 1e-3:
            continue
        t = min(r / math.tan(half), 0.49 * legs[i - 1], 0.49 * legs[i])
        q = t * math.tan(half)
        a, b = p[i] + u * t, p[i] + w * t
        mid = p[i] + (u + w).normalize() * (q / math.sin(half) - q)
        edges += [Part.makeLine(last, a), Part.Arc(a, mid, b).toShape()]
        last = b
    edges.append(Part.makeLine(last, p[-1]))
    circle = Part.Wire(Part.makeCircle(d / 2, p[0], p[1] - p[0]))
    return Part.Wire(edges).makePipeShell([circle], True, False)


def text(s, height, pl, depth=0.3, align="c", fit=None):
    """Raised letters in the local xy plane, not wider than fit; origin = centre (or left end) of
    the line, half way up a capital.
    """
    faces = [
        Part.makeFace(w, "Part::FaceMakerBullseye")
        for w in Part.makeWireString(s, FONT, height / 0.729, 0)
        if w
    ]
    b = Part.makeCompound(faces).BoundBox
    k = min(1.0, fit / b.XLength) if fit else 1.0
    if k < 1:
        faces = [f.scaled(k, V()) for f in faces]
    t = Part.makeCompound([f.extrude(V(0, 0, depth)) for f in faces])
    b = t.BoundBox
    t.translate(V(-b.XMin if align == "l" else -(b.XMin + b.XMax) / 2, -height * k / 2, 0))
    return placed(t, pl)


# Screws

def cap_screw(p, axis, m):
    """Head of an ISO 4762 screw that sits on the surface at p; the axis points out of the surface.
    """
    a = V(*axis).normalize()
    return cyl(p, a, 1.5 * m, m).cut(hexa(V(*p) + a * (0.45 * m), a, 0.8 * m, m))


def hex_bolt(p, axis, m):
    a = V(*axis).normalize()
    return cyl(p, a, 2.1 * m, 0.2 * m).fuse(hexa(V(*p) + a * (0.2 * m), a, 1.6 * m, 0.65 * m))


def pan_screw(p, axis, m):
    """Pan head with a cross slot."""
    a = V(*axis).normalize()
    s = cyl(p, a, 1.9 * m, 0.6 * m)
    pl = App.Placement(V(*p) + a * (0.35 * m), App.Rotation(Z, a))
    w, arm = 0.16 * m, 0.55 * m
    return s.cut(
        [placed(box(-arm, -w, 0, arm, w, m), pl), placed(box(-w, -arm, 0, w, arm, m), pl)]
    )


# Lists of parts: (key, label, shape, colour[, transparency])

def spacing(word, height, gap=0.16):
    """Position of the centre of every letter from the start of the word, and the length of the
    word.
    """
    x, out = 0.0, []
    for ch in word:
        w = height * 0.38 if ch == " " else text(ch, height, at()).BoundBox.XLength
        out.append(x + w / 2)
        x += w + gap * height
    return out, x - gap * height


def moved(parts, pl, prefix=""):
    return [(prefix + p[0], p[1], placed(p[2], pl), *p[3:]) for p in parts]


def mirrored(parts, axis, prefix=""):
    """Mirror image in the plane through the origin."""
    return [(prefix + p[0], p[1], p[2].mirror(V(), V(*axis)), *p[3:]) for p in parts]
