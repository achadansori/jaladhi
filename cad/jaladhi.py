"""Jaladhi, a catamaran ASV for offshore surveys.

    cad/run_cad.sh jaladhi.py

Writes jaladhi.FCStd, png/*.png and ../analysis/massa.json. Units mm; x forward from midship,
y port, z up from the keel line. hull_form.py holds the hull lines, components.py the bought parts.

Change the numbers below and run it again, then run export_gazebo.py to renew the simulation. For
changes by hand edit the FCStd file and run only export_gazebo.py.
"""

import collections
import json
import math
import os
import pathlib
import sys
import time
import traceback

import FreeCAD as App
import FreeCADGui as Gui
import Part

HERE = pathlib.Path(os.environ.get("JALADHI_CAD") or pathlib.Path(__file__).resolve().parent)
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True
import components as c  # noqa: E402
import hull_form as hf  # noqa: E402
from shapes import (  # noqa: E402
    ALU, BLACK, RUBBER, STEEL, V, WHITE, X, Y, Z, at, box, cyl, frame, fuse, many, moved,
    pan_screw, placed, prism, rbox, ring, spacing, text, tube,
)


# Main dimensions
HALF = hf.SPACING * 500   # y of the hull centre planes
X_AFT, X_FWD = -650, 110  # the two crossbeams
Z_BEAM = 440              # axis of the frame
X_BOX = -330              # centre of the electronics box
Z_DECK = Z_BEAM + 23
X_MAST, Z_MAST = X_FWD + 40, 1062  # sensor mast: axis and top
X_LIDAR, Z_LIDAR = X_MAST + 85, 640  # bottom of the RPLIDAR; its laser plane is 31 mm higher
Z_CAM = Z_MAST + 38  # optical axes of the five cameras
R_CAM = 125          # radius of the ring of lenses; closer and the housings would touch
# Five cameras of 70.4 degrees see all around (COLREG Rule 5, look-out). With three, vessels from
# astern stayed unseen: uji/kamera.py
# x, y, yaw in degrees
CAMERAS = {
    k: (X_MAST + R_CAM * math.cos(math.radians(a)), R_CAM * math.sin(math.radians(a)), a)
    for k, a in (
        ("front", 0), ("port", 72), ("starboard", -72), ("port_aft", 144), ("starboard_aft", -144)
    )
}
# x, y, direction of the thrust
THRUSTERS = {1: (220, HALF, -45), 2: (220, -HALF, 45), 3: (-580, HALF, 45), 4: (-580, -HALF, -45)}
Z_THRUSTER = -72
X_POLE = X_AFT - 20 - 6 - 12.5  # the three poles behind the aft crossbeam
PROFILE = 1.74  # kg/m, aluminium profile 40 x 40 light (item 8 40x40 light, RS PRO 1.75)
SANDWICH = 2.9  # kg/m2: 3 mm balsa, glass and epoxy on both sides, paint (k)

# Mass of one component in g and where the number comes from; (k) = estimate
MASS = {
    "T200": (427, "Blue Robotics"),
    "Strut": (95, "(k)"),
    "Battery": (1152, "Blue Robotics"),
    "Esc": (16.3, "Blue Robotics"),
    "Psm": (12, "(k)"),
    "Nmos": (9, "(k)"),
    "Buck": (22, "(k)"),
    "Jetson": (248, "Waveshare"),
    "Pixhawk": (38, "ArduPilot"),
    "Mega": (37, "Arduino"),
    "Here3": (48.8, "CubePilot"),
    "Lidar": (190, "Slamtec"),
    "Camera": (162, "Logitech"),
    "Pod": (210, "(k)"),
    "Receiver": (19.3, "FlySky"),
    "Radio": (24, "(k)"),
    "Hub": (60, "(k)"),
    "Sonar": (187, "Blue Robotics"),
    "Anemometer": (320, "(k)"),
    "Vane": (300, "(k)"),
    "Box": (2300, "(k)"),
    "Reflector": (750, "(k)"),
    "Light": (60, "(k)"),
    "Antenna": (25, "(k)"),
    "Gland": (28, "(k)"),
    "Plug": (30, "(k)"),
    "Clamp": (45, "(k)"),
    "Handle": (90, "(k)"),
    "Bracket": (95, "(k)"),
    "Foot": (145, "(k)"),
}
# g/cm3
DENSITY = {
    "alu": 2.70, "steel": 7.9, "acp": 1.45, "foam": 0.035, "asa": 1.07, "rubber": 1.2,
    "cable": 2.2, "hdpe": 0.95,
}

LOG = open(HERE / "jaladhi.log", "w")
t0 = time.time()
Made = collections.namedtuple("Made", "obj shape group component")
made, masses, labels = {}, [], collections.Counter()
doc = _group = None


def log(*a):
    print(f"{time.time() - t0:5.1f} s", *a, file=LOG, flush=True)


def group(name, label):
    global _group
    _group = doc.addObject("App::Part", name)
    _group.Label = label


def unique(label):
    labels[label] += 1
    return label if labels[label] == 1 else f"{label} ({labels[label]})"


def put(name, label, parts, pl=at(), mass=None, density=None, source=""):
    """One component: a group that can be moved as a whole. mass in g for the whole component, or
    density in g/cm3.
    """
    comp = doc.addObject("App::Part", name)
    assert comp.Name == name, (name, comp.Name)
    comp.Label, comp.Placement = unique(label), pl
    _group.addObject(comp)
    shapes = []
    for key, lab, shape, colour, *alpha in parts:
        f = doc.addObject("Part::Feature", name + (key or "Body"))
        f.Label, f.Shape = unique(lab), shape
        f.ViewObject.ShapeColor, f.ViewObject.LineWidth = colour, 1
        f.ViewObject.Transparency = alpha[0] if alpha else 0
        f.ViewObject.DisplayMode = "Shaded"
        comp.addObject(f)
        shapes.append(placed(shape, pl))
        made[f.Name] = Made(f, shapes[-1], _group.Name, name)
    vol = sum(s.Volume for s in shapes)
    if mass is None:
        mass = vol / 1000 * density
        source = source or "volume x massa jenis"
    comp.addProperty("App::PropertyFloat", "Massa_g", "Jaladhi").Massa_g = round(mass, 1)
    comp.addProperty("App::PropertyString", "Sumber", "Jaladhi").Sumber = source
    cg = V()
    solids = [q for s in shapes for q in (s.Solids or [s])]
    vol = sum(q.Volume for q in solids)
    for q in solids:
        cg += q.CenterOfMass * (q.Volume / vol)
    i6 = [0.0] * 6  # xx yy zz xy xz yz about the centre of the component, in kg m2
    for q in solids:
        m, r, w = q.MatrixOfInertia, (q.CenterOfMass - cg), q.Volume
        k = mass / vol * 1e-9
        for n, (a, b, d) in enumerate(
            (
                (m.A11, r.y ** 2 + r.z ** 2, 1),
                (m.A22, r.x ** 2 + r.z ** 2, 1),
                (m.A33, r.x ** 2 + r.y ** 2, 1),
                (m.A12, r.x * r.y, -1),
                (m.A13, r.x * r.z, -1),
                (m.A23, r.y * r.z, -1),
            )
        ):
            i6[n] += k * (a + d * w * b)
    masses.append(
        dict(
            name=name,
            label=comp.Label,
            group=_group.Name,
            mass=mass / 1000,
            cg=[cg.x / 1000, cg.y / 1000, cg.z / 1000],
            inertia=i6,
            source=source,
        )
    )
    return comp


def known(name, label, parts, kind, pl=at(), extra=0.0):
    m, s = MASS[kind]
    return put(name, label, parts, pl, mass=m + extra, source=s)


# Hull

def curve(p):
    b = Part.BSplineCurve()
    b.interpolate([V(*q) for q in p])
    return b.toShape()


def hull_solid(inset=0.0):
    """Solid between keel, chine and deck edge: ruled panels, as the plywood or balsa sheets would
    be bent.
    """
    x, k, cy, cz, dy, dz = (q * 1000 for q in hf.lines(41, inset))
    o = 0 * x
    keel, chine, deck = curve(zip(x, o, k)), curve(zip(x, cy, cz)), curve(zip(x, dy, dz))
    chine2, deck2 = curve(zip(x, -cy, cz)), curve(zip(x, -dy, dz))
    faces = [
        Part.makeRuledSurface(a, b)
        for a, b in ((keel, chine), (chine, deck), (deck, deck2), (deck2, chine2), (chine2, keel))
    ]
    for i in (0, -1):
        p = [
            V(x[i], 0, k[i]), V(x[i], cy[i], cz[i]), V(x[i], dy[i], dz[i]), V(x[i], -dy[i], dz[i]),
            V(x[i], -cy[i], cz[i]),
        ]
        faces.append(Part.Face(Part.makePolygon(p + p[:1])))
    shell = Part.makeShell(faces)
    shell.sewShape(0.01)
    s = Part.makeSolid(shell.Shells[0] if shell.Shells else shell)
    return s if s.Volume > 0 else s.reversed()


# side view x, z of the stern fins
SKEG = [(-650, 40), (-690, -118), (-705, -125), (-878, -125), (-885, -118), (-885, 70), (-650, 70)]
HATCH = (-560, -90, 65)  # x from, to, half width


def hulls():
    outer, inner = hull_solid(), hull_solid(hf.SKIN)
    log(
        f"hull: {outer.Volume / 1e6:.1f} litre, inside {inner.Volume / 1e6:.1f} litre, valid "
        f"{outer.isValid()} {inner.isValid()}"
    )
    x0, x1, w = HATCH
    skin = outer.cut(inner).cut(box(x0, -w, 280, x1, w, 320))
    top = skin.common(box(-1000, -200, 296.2, 1000, 200, 400))
    split = [s for s in top.Solids if s.Volume > 1000]
    area = sum(f.Area for f in outer.Faces) / 1e6
    foam = inner.common(box(330, -200, 0, 640, 200, 400))
    walls = many(
        *[
            inner.common(box(x, -200, 0, x + 4, 200, 400)).cut(cyl((x - 5, 40, 230), X, 14, 20))
            for x in (-590, -60, 326)
        ],
    )
    lx, _, lcy, lcz, ldy, ldz = hf.lines(181)
    stem = [(a * 1000, 0, b * 1000) for a, b in zip(*[q[-34::6] for q in (lx, hf.lines(181)[1])])]
    for tag, word, s in (("Port", "kiri", 1), ("Starboard", "kanan", -1)):
        group("Hull" + tag, f"Lambung {word}")
        pl = at(0, s * HALF, 0)
        body = skin.cut(top)
        put(
            f"Hull{tag}Skin",
            f"Kulit lambung {word}",
            [
                ("", f"Kulit balsa dan fiberglass {word}", body, c.HULL),
                ("Deck", f"Geladak {word}", many(*split), c.DECKC),
            ],
            pl,
            mass=area * SANDWICH * 1000,
            source=f"{area:.2f} m2 x {SANDWICH} kg/m2 (k)",
        )
        put(
            f"Hull{tag}Walls",
            f"Sekat kedap {word}",
            [("", f"Sekat {word}", walls, WHITE)],
            pl,
            density=0.45,
            source="triplek balsa (k)",
        )
        put(
            f"Hull{tag}Foam",
            f"Busa apung {word}",
            [("", f"Busa PU {word}", foam, (0.95, 0.88, 0.55))],
            pl,
            density=DENSITY["foam"],
        )
        put(
            f"Hull{tag}Bumper",
            f"Karet haluan {word}",
            [("", f"Karet EPDM {word}", tube(stem, 20, 60), (0.12, 0.12, 0.12))],
            pl,
            density=DENSITY["rubber"],
        )
        skeg = prism(SKEG, 12, frame((0, 6, 0), X, Z)).cut(outer)
        put(
            f"Hull{tag}Skeg",
            f"Skeg {word}",
            [("", f"Skeg {word}", skeg, c.HULL)],
            pl,
            density=0.75,
            source="triplek laut + fiberglass (k)",
        )
        rim = box(x0 - 14, -w - 10, 296, x1 + 14, w + 10, 312).cut(box(x0, -w, 290, x1, w, 320))
        lid = rbox(x0 - 20, -w - 16, 314, x1 + 20, w + 16, 334, 10).cut(
            rbox(x0 - 15, -w - 11, 310, x1 + 15, w + 11, 330, 6)
        )
        seal = box(x0 - 12, -w - 8, 312, x1 + 12, w + 8, 314).cut(
            box(x0 - 2, -w - 1, 311, x1 + 2, w + 1, 315)
        )
        latch = many(
            *[
                box(x - 9, y * (w + 16) - 3, 312, x + 9, y * (w + 16) + 3, 332)
                for x in (x0 + 30, (x0 + x1) / 2, x1 - 30)
                for y in (-1, 1)
            ],
        )
        put(
            f"Hull{tag}Hatch",
            f"Palka baterai {word}",
            [
                ("Rim", f"Bibir palka {word}", rim, c.HULL),
                ("Lid", f"Tutup palka {word}", lid, c.HULL),
                ("Seal", f"Karet palka {word}", seal, RUBBER),
                ("Latch", f"Kancing palka {word}", latch, STEEL),
            ],
            pl,
            mass=520,
            source="(k)",
        )
        letters = []  # one letter at a time, so the name follows the curved side
        where, long_ = spacing("JALADHI", 82)
        for ch, q in zip("JALADHI", where):
            x = (-800 + q if s < 0 else -800 + long_ - q) / 1000
            q0, q1 = hf.section(x - 0.02), hf.section(x + 0.02)
            mid = (q0[1] + q0[2] + q1[1] + q1[2]) * 250
            fwd = V(40, (q1[1, 0] + q1[2, 0] - q0[1, 0] - q0[2, 0]) * 500, 0).normalize()
            up = V(0, (q0[2, 0] - q0[1, 0]), (q0[2, 1] - q0[1, 1])).normalize()
            nrm = fwd.cross(up).normalize() * -1  # outwards on port

            def m(v):
                return V(v.x, s * v.y, v.z)

            letters.append(
                text(
                    ch,
                    82,
                    frame(m(V(x * 1000, mid[0], mid[1])) + m(nrm) * 0.2, m(fwd) * -s, m(up)),
                    0.8,
                )
            )
        put(
            f"Hull{tag}Name",
            f"Tulisan {word}",
            [("", f"JALADHI {word}", many(*letters), WHITE)],
            pl,
            mass=8,
            source="stiker (k)",
        )


# Frame

def frame_and_deck():
    group("Frame", "Rangka aluminium 4040")

    def beam(name, label, p, axis, length, caps=(0, 1)):
        ends = [
            c.end_cap(V(*p) + V(*axis) * (length * k), V(*axis) * (1 if k else -1)) for k in caps
        ]
        put(
            name,
            f"{label} 4040 x {length:.0f}",
            [("", f"Profil {label.lower()}", c.profile(p, axis, length), ALU)] + (
                [("Caps", "Tutup profil", many(*ends), BLACK)] if ends else []
            ),
            mass=PROFILE * length,
            source="item 8 40x40 light, 1,74 kg/m",
        )

    for x, tag, word in ((X_AFT, "Aft", "belakang"), (X_FWD, "Fwd", "depan")):
        beam(f"Beam{tag}", f"Balok melintang {word}", (x, -HALF - 20, Z_BEAM), Y, 2 * HALF + 40)
        z = hf.section(x / 1000)[2, 1] * 1000
        for s, side_, ws in ((1, "Port", "kiri"), (-1, "Stbd", "kanan")):
            known(f"Foot{tag}{side_}", "Pelat kaki", c.foot_plate(), "Foot", at(x, s * HALF, z))
            beam(
                f"Post{tag}{side_}", f"Tiang {word} {ws}", (x, s * HALF, z + 5), Z,
                Z_BEAM - 20 - z - 5, (),
            )
            for k, turn_ in (("A", 0), ("B", 180)):
                known(
                    f"Knee{tag}{side_}{k}",
                    "Siku tiang",
                    c.angle_bracket(),
                    "Bracket",
                    App.Placement(
                        V(x + (20 if k == "A" else -20), s * HALF, z + 5), App.Rotation(Z, turn_)
                    ),
                )
    for s, tag, word in ((1, "Port", "kiri"), (-1, "Stbd", "kanan")):
        beam(
            f"Rail{tag}", f"Balok memanjang {word}", (X_AFT + 20, s * 230, Z_BEAM), X,
            X_FWD - X_AFT - 40, (),
        )
        for x, k, deg in ((X_AFT + 20, "Aft", 0), (X_FWD - 20, "Fwd", 180)):
            pl = App.Placement(
                V(x, s * 210, Z_BEAM),
                App.Rotation(V(1 if deg == 0 else -1, 0, 0), V(), V(0, -s, 0), "XZY"),
            )
            known(f"Corner{k}{tag}", "Siku rangka", c.angle_bracket(), "Bracket", pl)
    plate = rbox(X_AFT - 20, -262, Z_DECK - 3, X_FWD + 20, 262, Z_DECK, 12)
    screws = many(
        *[
            pan_screw((x, s * 230, Z_DECK), Z, 5)
            for x in (X_AFT + 40, X_AFT + 220, X_FWD - 250, X_FWD - 60)
            for s in (-1, 1)
        ],
    )
    put(
        "DeckPlate",
        "Pelat geladak ACP 3 mm",
        [("", "Pelat ACP", plate, WHITE), ("Screws", "Baut pelat", screws, STEEL)],
        density=DENSITY["acp"],
    )
    for s, tag in ((1, "Port"), (-1, "Stbd")):
        for x, k in ((X_AFT + 60, "Aft"), (X_FWD - 80, "Fwd")):
            known(
                f"Handle{tag}{k}", "Gagang angkat", c.grab_handle(), "Handle",
                at(x, s * 230, Z_DECK),
            )
    beam("Mast", "Tiang sensor", (X_MAST, 0, Z_BEAM - 40), Z, Z_MAST - Z_BEAM + 40, ())
    for s, k in ((1, "A"), (-1, "B")):
        pl = App.Placement(
            V(X_FWD + 20, s * 20, Z_BEAM), App.Rotation(V(0, s, 0), V(), V(1, 0, 0), "XZY")
        )
        known(f"MastKnee{k}", "Siku tiang sensor", c.angle_bracket(), "Bracket", pl)


# Propulsion and power

def propulsion():
    group("Propulsion", "Propulsi Omni-X")
    for n, (x, y, deg) in THRUSTERS.items():
        cw = n in (1, 4)
        pl = App.Placement(V(x, y, Z_THRUSTER), App.Rotation(Z, deg))
        known(f"Thruster{n}", f"T200 nomor {n}", c.t200(cw), "T200", pl)
        known(
            f"Strut{n}", f"Dudukan thruster {n}", c.thruster_strut(), "Strut",
            at(x, y, Z_THRUSTER + 50),
        )
    group("Power", "Baterai dan ESC")
    for s, tag, word in ((1, "Port", "kiri"), (-1, "Stbd", "kanan")):
        for k, x in enumerate((-470, -310), 1):
            known(
                f"Battery{tag}{k}", f"Baterai {word} {k}", c.battery(), "Battery",
                at(x, s * HALF, 72),
            )
        tray = box(-60, -45, 118, 50, 45, 121)
        put(
            f"Tray{tag}",
            f"Dudukan ESC {word}",
            [("", "Pelat ESC", tray, ALU)],
            at(-165, s * HALF, 0),
            density=DENSITY["alu"],
        )
        for k, y in enumerate((-22, 22), 1):
            known(
                f"Esc{tag}{k}", f"ESC {word} {k}", c.basic_esc(), "Esc",
                at(-165, s * HALF + y, 121),
            )
        known(
            f"Psm{tag}", f"Sensor daya {word}", c.power_sense(), "Psm", at(-215, s * HALF - 9, 121)
        )
        known(
            f"Nmos{tag}", f"Pemutus {word}", c.nmos_cutoff(), "Nmos", at(-214, s * HALF + 28, 122)
        )


# Electronics

def electronics():
    group("Electronics", "Box elektronik")
    o = at(X_BOX, 0, Z_DECK + 12)

    def inside(x, y, z=17, deg=0):
        return o.multiply(App.Placement(V(x, y, z), App.Rotation(Z, deg)))

    holes = many(*[cyl((-210, y, 40), X, 17, 30) for y in (-60, -20, 20, 60)])
    parts = [
        (k, lab, shape.cut(holes) if k == "Tub" else shape, *rest)
        for k, lab, shape, *rest in c.electronics_box()
    ]
    known("Box", "Box IP66 400 x 300 x 160", parts, "Box", o)
    known("Jetson", "Jetson Nano", c.jetson_nano(), "Jetson", inside(80, 42))
    known("Pixhawk", "Pixhawk 2.4.8", c.pixhawk(), "Pixhawk", inside(5, 0, 16))
    known("Mega", "Arduino Mega 2560", c.arduino_mega(), "Mega", inside(80, -124))
    known("BatteryMain", "Baterai utama", c.battery(), "Battery", inside(-12, -86, 52))
    for k in range(4):
        known(
            f"Buck{k + 1}", f"Buck 5 V 5 A {k + 1}", c.buck_5v5a(), "Buck",
            inside(-182, -128 + 30 * k),
        )
        known(
            f"Nmos{k + 1}", f"Pemutus NMOS {k + 1}", c.nmos_cutoff(), "Nmos",
            inside(-122, -125 + 30 * k),
        )
        known(
            f"Psm{k + 1}", f"Sensor daya {k + 1}", c.power_sense(), "Psm", inside(-176, 0 + 24 * k)
        )
    known("Receiver", "Penerima RC", c.fs_ia10b(), "Receiver", inside(-70, 96))
    known("Radio", "Telemetri", c.sik_radio(), "Radio", inside(-135, 60))
    hub = [
        ("", "Hub USB 4 port", rbox(0, 0, 0, 88, 32, 12, 3), BLACK),
        (
            "Ports",
            "Port hub",
            many(*[box(8 + 20 * k, -0.6, 3, 21 + 20 * k, 1, 9) for k in range(4)]),
            ALU,
        ),
    ]
    known("Hub", "Hub USB", hub, "Hub", inside(-30, 42))

    def wall(y, z, m=16):
        return App.Placement(V(X_BOX - 200, y, z), App.Rotation(Z, V(-1, 0, 0)))

    for k, y in enumerate((-60, -20, 20, 60), 1):
        known(f"Gland{k}", "Gland M16", c.gland(16, 4), "Gland", wall(y, 515))

    def side_(x, s, z):
        return App.Placement(V(x, s * 150, z), App.Rotation(Z, V(0, s, 0)))

    for k, (x, s) in enumerate(((-120, 1), (-170, 1), (-120, -1), (-170, -1)), 1):
        known(f"Plug{k}", "Konektor SP13", c.sp13(), "Plug", side_(x, s, 520))
    for k, (y, what) in enumerate(
        ((112, "Antena telemetri 433 MHz"), (-112, "Antena WiFi 2,4 GHz")), 1
    ):
        elbow = (
            "Elbow",
            "Siku SMA",
            many(
                cyl((X_BOX - 200, 0, 560), (-1, 0, 0), 8, 14), cyl((X_BOX - 210, 0, 556), Z, 8, 12)
            ),
            c.GOLD,
        )
        known(
            f"Antenna{k}",
            what,
            moved(c.antenna(150 if k == 1 else 108), at(X_BOX - 210, 0, 568)) + [elbow],
            "Antenna",
            at(0, y, 0),
        )


# Sensors

def sensors():
    group("Perception", "Kamera, LiDAR, GNSS")
    shelf = many(
        box(X_MAST + 20, -30, Z_LIDAR - 5, X_LIDAR + 30, 30, Z_LIDAR),
        prism([(0, 0), (70, 0), (0, -50)], 5, frame((X_MAST + 20, 2.5, Z_LIDAR - 5), X, Z)),
        box(X_MAST + 20, -20, Z_LIDAR - 60, X_MAST + 24, 20, Z_LIDAR - 5),
    )
    put(
        "LidarShelf",
        "Rak LiDAR",
        [("", "Rak aluminium 5 mm", shelf, ALU)],
        density=DENSITY["alu"],
    )
    known("Lidar", "RPLIDAR A2M12", c.rplidar_a2m12(), "Lidar", at(X_LIDAR, 0, Z_LIDAR))
    z = Z_LIDAR + 41 + 24
    cap = many(
        cyl((X_LIDAR, 0, z), Z, 112, 3),
        box(X_MAST + 20, -18, z, X_LIDAR - 40, 18, z + 3),
        box(X_MAST + 20, -18, z, X_MAST + 23, 18, z + 40),
    )
    put(
        "LidarCap",
        "Tudung percikan LiDAR",
        [("", "Tudung ASA", cap, WHITE)],
        density=DENSITY["asa"],
    )
    arms = [box(0, -28, 0, R_CAM - 8, 28, 4) for _ in CAMERAS]
    for arm, (_, _, deg) in zip(arms, CAMERAS.values()):
        arm.Placement = App.Placement(V(X_MAST, 0, Z_MAST), App.Rotation(Z, deg))
    put(
        "CameraPlate",
        "Pelat kamera",
        [("", "Pelat aluminium 4 mm", fuse(*arms), ALU)],
        density=DENSITY["alu"],
    )
    for k, (x, y, deg) in CAMERAS.items():
        tag = {
            "front": "Front", "port": "Port", "starboard": "Stbd", "port_aft": "PortAft",
            "starboard_aft": "StbdAft",
        }[k]
        word = {
            "front": "depan",
            "port": "kiri",
            "starboard": "kanan",
            "port_aft": "buritan kiri",
            "starboard_aft": "buritan kanan",
        }[k]
        pl = App.Placement(V(x, y, Z_CAM), App.Rotation(Z, deg))
        known(f"Camera{tag}", f"Logitech C920 {word}", c.c920(), "Camera", pl)
        known(f"Pod{tag}", f"Rumah kamera {word}", c.camera_pod(), "Pod", pl)

    def pole(tag, label, y, top):
        put(
            f"Pole{tag}",
            f"Tiang {label}",
            [
                (
                    "",
                    f"Pipa aluminium 25 mm {label}",
                    ring((X_POLE, y, 418), Z, 25, 22, top - 418),
                    ALU,
                )
            ],
            density=DENSITY["alu"],
        )
        for k, z in enumerate((432, 0), 1):
            if z:
                known(
                    f"Clamp{tag}",
                    f"Klem {label}",
                    c.pole_clamp(25),
                    "Clamp",
                    App.Placement(V(X_POLE, y, Z_BEAM), App.Rotation(Z, -90)),
                )

    pole("Gnss", "GNSS", 0, 1000)
    known("Here3", "GNSS RTK HERE3", c.here3(), "Here3", at(X_POLE, 0, 1000))
    group("Survey", "Sensor survei")
    pole("Wind", "anemometer", 200, 930)
    known(
        "Anemometer", "Anemometer RS-FSJT-N01", c.anemometer(), "Anemometer", at(X_POLE, 200, 930)
    )
    pole("Vane", "arah angin", -200, 930)
    known("Vane", "Sensor arah angin RS-FXJT-N01", c.wind_vane(), "Vane", at(X_POLE, -200, 930))
    known(
        "Sonar",
        "Echosounder Ping2",
        c.ping2() + [
            (
                "Pad",
                "Bantalan sonar",
                prism(
                    [(-46, 0), (-26, 20), (26, 20), (46, 0), (26, -20), (-26, -20)],
                    14,
                    at(0, 0, 25),
                ),
                BLACK,
            )
        ],
        "Sonar",
        at(-120, -HALF, -31),
    )
    group("Signals", "Lampu dan reflektor")
    for s, tag, word in ((1, "Port", "merah"), (-1, "Stbd", "hijau")):
        known(
            f"Sidelight{tag}",
            f"Lampu lambung {word}",
            c.sidelight(s > 0),
            "Light",
            at(X_FWD, s * (HALF - 8), Z_BEAM + 20 + 18),
        )
    stalk = [("", "Tiang lampu", cyl((X_MAST - 15, 0, Z_MAST + 4), Z, 16, 116), ALU)]
    put("LightPole", "Tiang lampu 16 mm", stalk, density=DENSITY["alu"])
    known(
        "AllRound",
        "Lampu putih keliling",
        c.all_round_light(),
        "Light",
        at(X_MAST - 15, 0, Z_MAST + 120),
    )
    known(
        "Reflector",
        "Reflektor radar",
        c.radar_reflector(),
        "Reflector",
        at(X_MAST - 20 - 28, 0, Z_DECK + 4),
    )


def cables():
    group("Cables", "Kabel")
    k = DENSITY["cable"]

    def run(name, label, d, p, r=None):
        return put(name, label, [("", label, tube(p, d, r), BLACK)], density=k)

    for s, tag, word in ((1, "Port", "kiri"), (-1, "Stbd", "kanan")):
        for i, x in enumerate((X_BOX + 100, X_BOX + 50)):
            run(
                f"Loom{tag}{i}",
                f"Kabel lambung {word} {i + 1}",
                9,
                [(x, s * 190, 520), (x, s * 285, 520), (x, s * 322, 440), (x, s * 332, 336)],
                30,
            )
    for n, (x, y, _) in THRUSTERS.items():
        run(
            f"ThrusterCable{n}",
            f"Kabel thruster {n}",
            7,
            [(x - 26, y, Z_THRUSTER + 56), (x - 40, y, Z_THRUSTER + 64), (x - 46, y, 12)],
            10,
        )
    for i, y in enumerate((-10, -5, 0, 5, 10)):
        run(
            f"MastLoom{i}",
            f"Kabel USB tiang {i + 1}",
            5,
            [
                (X_BOX + 196, y * 4, 545),
                (X_MAST - 180, y * 4, 545),
                (X_MAST - 90, y * 2.8, 480),
                (X_MAST - 77 - abs(y), y * 2.9, 520),
                (X_MAST - 77 - abs(y), y * 2.9, 1040),
                (X_MAST - 50, y * 3.2, 1058),
            ],
            24,
        )
    run(
        "LidarCable",
        "Kabel LiDAR",
        5,
        [
            (X_LIDAR - 34, -6, Z_LIDAR + 8),
            (X_MAST + 34, -10, Z_LIDAR + 8),
            (X_MAST + 26, -26, Z_LIDAR + 4),
            (X_MAST + 24, -26, 480),
            (X_MAST - 20, -34, 470),
            (X_MAST - 180, -52, 500),
            (X_BOX + 200, -52, 520),
        ],
        14,
    )
    run(
        "GnssCable",
        "Kabel HERE3",
        4,
        [
            (X_POLE + 16, 0, 995), (X_POLE + 16, 0, 560), (X_AFT + 90, 20, 515),
            (X_BOX - 226, 20, 515),
        ],
        18,
    )
    run(
        "WindCable",
        "Kabel anemometer",
        5,
        [
            (X_POLE + 16, 200, 925), (X_POLE + 16, 200, 500), (X_AFT + 40, 120, 480),
            (X_AFT + 90, 60, 515), (X_BOX - 226, 60, 515),
        ],
        18,
    )
    run(
        "VaneCable",
        "Kabel arah angin",
        5,
        [
            (X_POLE + 16, -200, 925), (X_POLE + 16, -200, 500), (X_AFT + 40, -120, 480),
            (X_AFT + 90, -60, 515), (X_BOX - 226, -60, 515),
        ],
        18,
    )


# Results

def skeg_area():
    """Side area of one skeg below the keel in m2."""
    v = [m.shape for m in made.values() if m.component == "HullPortSkeg"][0]
    return round(v.Volume / 12 / 1e6, 5)


def mass_report():
    m = sum(q["mass"] for q in masses)
    cg = [sum(q["mass"] * q["cg"][i] for q in masses) / m for i in range(3)]
    i6 = [0.0] * 6
    for q in masses:
        r = [q["cg"][i] - cg[i] for i in range(3)]
        add = (
            r[1] ** 2 + r[2] ** 2, r[0] ** 2 + r[2] ** 2, r[0] ** 2 + r[1] ** 2, -r[0] * r[1],
            -r[0] * r[2], -r[1] * r[2],
        )
        i6 = [float(a + b + q["mass"] * d) for a, b, d in zip(i6, q["inertia"], add)]
    out = dict(
        mass=m,
        cg=cg,
        inertia=dict(zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), i6)),
        frame="x forward from midship, y port, z up from keel; m, kg",
        components=masses,
        thrusters={
            n: [x / 1000, y / 1000, Z_THRUSTER / 1000, math.radians(d)]
            for n, (x, y, d) in THRUSTERS.items()
        },
        cameras={
            k: [x / 1000, y / 1000, Z_CAM / 1000, math.radians(d)]
            for k, (x, y, d) in CAMERAS.items()
        },
        lidar=[X_LIDAR / 1000, 0, (Z_LIDAR + 31) / 1000],
        skeg=dict(x=-0.77, z=-0.055, area=skeg_area(), span=0.145),
        gnss=[X_POLE / 1000, 0, 1.008],
        imu=[(X_BOX + 5) / 1000, 0, (Z_DECK + 12 + 24) / 1000],
        sonar=[-0.120, -HALF / 1000, -0.031],
        wind=[X_POLE / 1000, 0.2, 1.022],
    )
    (HERE.parent / "analysis" / "massa.json").write_text(json.dumps(out, indent=1))
    log(
        f"mass {m:.2f} kg, centre x {cg[0]:.3f} y {cg[1]:.4f} z {cg[2]:.3f} m, inertia",
        [round(q, 2) for q in i6],
    )
    by = collections.defaultdict(float)
    for q in masses:
        by[q["group"]] += q["mass"]
    log("by group:", {k: round(float(q), 2) for k, q in by.items()})


def collisions():
    """Components that cut into each other. The hull is left out: struts, sonar and feet are glued
    into it.
    """
    skip = ("HullPort", "HullStarboard", "Cables")
    solids = collections.defaultdict(list)
    for m in made.values():
        if m.group not in skip:
            solids[m.component].append(m.shape)
    names, bad = list(solids), []
    bb = {n: [s.BoundBox for s in solids[n]] for n in names}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = 0
            for s, p in zip(solids[a], bb[a]):
                for t, q in zip(solids[b], bb[b]):
                    if p.intersect(q):
                        v += s.common(t).Volume
            if v > 60:
                bad.append(f"{a} and {b}: {v:.0f} mm3")
    return bad


def pictures():
    from PIL import Image, ImageChops
    (HERE / "png").mkdir(exist_ok=True)
    view = Gui.getDocument(doc.Name).activeView()

    def shot(name, direction, show, up=Z, size=(2200, 1500), camera="Perspective"):
        for m in made.values():
            m.obj.ViewObject.Visibility = bool(show(m))
        view.setCameraType(camera)
        z = V(*direction).normalize()
        x = up.cross(z).normalize()
        view.setCameraOrientation(App.Rotation(x, z.cross(x), z, "ZXY").Q)
        view.fitAll()
        path = str(HERE / "png" / f"{name}.png")
        view.saveImage(path, *size, "White")
        im = Image.open(path).convert("RGB")
        x0, y0, x1, y1 = ImageChops.difference(im, Image.new("RGB", im.size, "white")).getbbox()
        im.crop(
            (max(0, x0 - 30), max(0, y0 - 30), min(im.width, x1 + 30), min(im.height, y1 + 30))
        ).save(path)

    def every(m):
        return True

    shot("jaladhi", (1, -1.05, 0.62), every)
    shot("jaladhi_belakang", (-1, 0.9, 0.55), every)
    shot("jaladhi_samping", (0, -1, 0), every, camera="Orthographic")
    shot("jaladhi_depan", (1, 0, 0), every, camera="Orthographic", size=(1500, 1500))
    shot("jaladhi_atas", (0, 0, 1), every, up=Y, camera="Orthographic")
    shot(
        "sensor",
        (1, -0.75, 0.35),
        lambda m: m.group in ("Perception",)
        and "Pole" not in m.component
        and m.component not in ("Here3", "ClampGnss")
        or m.component in ("Mast", "AllRound", "LightPole", "Reflector"),
        size=(1300, 1700),
    )
    shot(
        "elektronik",
        (0.25, -0.75, 1.3),
        lambda m: m.group == "Electronics" and m.obj.Name != "BoxLid",
    )
    shot(
        "propulsi",
        (0.8, -1, -0.45),
        lambda m: m.group in ("Propulsion", "HullPort", "HullStarboard") or m.component == "Sonar",
    )
    shot(
        "dalam_lambung",
        (0.5, -1, 0.9),
        lambda m: m.group == "Power" or m.component in (
            "HullPortWalls", "HullStarboardWalls", "HullPortFoam", "HullStarboardFoam"
        ),
    )
    for m in made.values():
        m.obj.ViewObject.Visibility = True


def main():
    global doc
    App.ParamGet("User parameter:BaseApp/Preferences/View").SetBool("ShowNaviCube", False)
    doc = App.newDocument("jaladhi")
    doc.License, doc.LicenseURL = "MIT", "https://opensource.org/license/mit"
    for build in (hulls, frame_and_deck, propulsion, electronics, sensors, cables):
        build()
        log(build.__name__)
    doc.recompute()
    bad = [n for n, m in made.items() if not m.shape.isValid() or m.shape.Volume <= 0]
    log(len(made), "parts in", len(masses), "components, invalid shapes:", bad or "none")
    mass_report()
    if "check" in os.environ.get("CAD", "check"):
        hits = collisions()
        for h in hits:
            log("OVERLAP", h)
        log("overlap check:", f"{len(hits)} places" if hits else "nothing cuts into anything else")
    if "nopictures" not in os.environ.get("CAD", ""):
        pictures()
        log("pictures")
    view = Gui.getDocument(doc.Name).activeView()
    view.setCameraType("Perspective")
    z = V(1, -1.05, 0.62).normalize()
    x = Z.cross(z).normalize()
    view.setCameraOrientation(App.Rotation(x, z.cross(x), z, "ZXY").Q)
    view.fitAll()
    doc.saveAs(str(HERE / "jaladhi.FCStd"))
    if "step" in os.environ.get("CAD", ""):
        Part.export([m.obj for m in made.values()], str(HERE / "jaladhi.step"))
    log("saved")


if __name__ in ("__main__", "jaladhi"):
    code = 0
    try:
        main()
    except BaseException:
        log(traceback.format_exc())
        code = 1
    LOG.close()
    sys.stdout.flush()
    os._exit(code)
