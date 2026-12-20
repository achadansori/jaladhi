"""Parts of Jaladhi drawn from their data sheets. Units mm; every function returns [(key, label,
shape, colour[, transparency]), ...].

Sizes without a mark come from the data sheet named in docs/hardware.md. (k) = estimate, measure
the real part before drilling holes.
"""

import math

import FreeCAD as App
import Part

from shapes import (
    ALU, BLACK, DARK, GLASS, RED, STEEL, V, WHITE, X, Y, Z, ZINC, at, box, cap_screw, cone,
    cyl, frame, fuse, hexa, many, moved, pan_screw, placed, prism, rbox, ring, text, tube,
    turn,
)

HULL = (0.05, 0.055, 0.065)
DECKC = (0.95, 0.38, 0.04)
PCB_G = (0.05, 0.30, 0.14)
PCB_T = (0.00, 0.42, 0.45)
PCB_B = (0.06, 0.16, 0.42)
SMOKE = (0.86, 0.90, 0.92)
GOLD = (0.83, 0.68, 0.28)
NAVRED = (0.85, 0.03, 0.05)
NAVGREEN = (0.02, 0.62, 0.25)
CASE = (0.80, 0.81, 0.79)


# Frame

def _profile_face():
    """Cross section of a 40 x 40 profile with 8 mm slots (item / Bosch style)."""
    s = [
        (-18, 20), (-4.1, 20), (-4.1, 15.5), (-10, 15.5), (-10, 13.5), (-4.6, 7.75), (4.6, 7.75),
        (10, 13.5), (10, 15.5), (4.1, 15.5), (4.1, 20), (18, 20),
    ]
    m = 18 + 2 / math.sqrt(2)

    def spin(p, k):
        for _ in range(k):
            p = (p[1], -p[0])
        return V(p[0], p[1], 0)

    e = []
    for k in range(4):
        q = [spin(p, k) for p in s]
        e += [Part.makeLine(a, b) for a, b in zip(q, q[1:])]
        e.append(Part.Arc(q[-1], spin((m, m), k), spin(s[0], k + 1)).toShape())
    return Part.Face(Part.Wire(e)).cut(Part.Face(Part.Wire(Part.makeCircle(3.4)))).Faces[0]


PROFILE = _profile_face()


def profile(p, axis, length):
    """4040 profile whose axis starts at p."""
    return placed(
        PROFILE.extrude(V(0, 0, length)), App.Placement(V(*p), App.Rotation(Z, V(*axis)))
    )


def end_cap(p, axis):
    """Plastic cap on the end of a 4040 profile."""
    return placed(
        rbox(-19.8, -19.8, 0, 19.8, 19.8, 3, 2), App.Placement(V(*p), App.Rotation(Z, V(*axis)))
    )


def angle_bracket():
    """Die-cast 40 x 40 x 36 bracket for two 4040 profiles, two M8 screws. Origin: inner corner,
    legs along +x and +z.
    """
    rib = [(5, 5), (38, 5), (38, 8), (8, 38), (5, 38)]
    b = fuse(
        box(0, -18, 0, 40, 18, 5),
        box(0, -18, 0, 5, 18, 40),
        *[prism(rib, 4, frame((0, y, 0), X, Z)) for y in (-14, 18)],
    )
    return [
        ("", "Angle bracket 40 x 40", b, ALU),
        (
            "Screws",
            "M8 screws and T-nuts",
            many(cap_screw((23, 0, 5), Z, 8), cap_screw((5, 0, 23), X, 8)),
            ZINC,
        ),
    ]


def foot_plate():
    """Aluminium foot between hull deck and post, 120 x 80 x 5, four M6 screws into deck inserts.
    """
    p = rbox(-60, -40, 0, 60, 40, 5, 8)
    return [
        ("", "Foot plate", p, ALU),
        (
            "Bolts",
            "M6 foot screws",
            many(*[cap_screw((a, b, 5), Z, 6) for a in (-48, 48) for b in (-29, 29)]),
            STEEL,
        ),
    ]


# Propulsion

def t200(cw=True):
    """Blue Robotics T200: 113 long, 100 diameter, propeller 76. Origin: propeller centre; thrust
    along +x; mounting face at z = +50.
    """

    def turned(points):
        p = [V(a, 0, r) for a, r in points]
        return Part.Face(Part.makePolygon(p + p[:1])).revolve(V(), X, 360)

    duct = turned(
        [
            (-31, 39.6), (-31, 43.5), (-20, 47.2), (0, 49), (18, 50), (29, 48.5), (33, 44.5),
            (29, 41), (16, 39),
        ]
    )
    lip = box(-20, -15, 44, 20, 15, 50).cut(cyl((-60, 0, 0), X, 80, 120))
    hub = turned([(-56, 0), (-56, 5), (-48, 13), (-34, 18.5), (-14, 19.5), (-14, 0)])
    core = turned([(-13, 0), (-13, 19.5), (20, 19.5), (36, 17.5), (49, 11), (57, 0)])
    vanes = many(
        *[placed(box(10, -1.6, 17, 28, 1.6, 41), turn((1, 0, 0), a)) for a in (60, 180, 300)]
    )
    blades = []
    for k in range(3):
        rings = []
        for r, chord, deg in ((17, 17, 48), (24, 22, 38), (31, 23, 31), (37.6, 18, 26)):
            t = 2.6 - 0.04 * r
            a = math.radians(deg) * (1 if cw else -1)
            u, w = V(math.sin(a), -math.cos(a), 0), V(math.cos(a), math.sin(a), 0)
            o = V(-26, 0, r)
            q = [
                o + u * (c * chord) + w * (s * t)
                for c, s in (
                    (-0.5, 0), (-0.2, 0.5), (0.25, 0.45), (0.5, 0), (0.25, -0.45), (-0.2, -0.5)
                )
            ]
            rings.append(Part.makePolygon(q + q[:1]))
        blades.append(placed(Part.makeLoft(rings, True, True), turn((1, 0, 0), 120 * k)))
    screws = many(
        *[cap_screw((a, b, 50), (0, 0, -1), 3) for a in (-9.5, 9.5) for b in (-9.5, 9.5)]
    )
    return [
        ("Duct", "T200 nozzle", fuse(duct, lip), BLACK),
        ("Core", "T200 motor", many(core, vanes), DARK),
        ("Prop", "76 mm propeller", many(hub, *blades), (0.80, 0.17, 0.08)),
        ("Screws", "M3 screws of the T200", screws, STEEL),
    ]


def thruster_strut():
    """Fairing between keel and thruster, printed in ASA on an aluminium core (k). Origin: mounting
    face of the thruster, +z up to the keel.
    """
    s = prism([(-34, 0), (-20, 9), (12, 10), (34, 0), (12, -10), (-20, -9)], 26)
    return [("", "Thruster strut", fuse(rbox(-22, -16, 0, 22, 16, 5, 4), s), (0.16, 0.17, 0.18))]


def battery():
    """Blue Robotics Li-ion 14.8 V 18 Ah: diameter 74.2, length 146. Axis along x, origin at the
    centre.
    """
    b = cyl((-73, 0, 0), X, 74.2, 146)
    return [
        ("", "Li-ion battery 4S 18 Ah", b, (0.10, 0.23, 0.55)),
        ("Band", "Battery label", ring((-40, 0, 0), X, 74.8, 74.0, 80), (0.92, 0.92, 0.90)),
        (
            "Text",
            "Battery lettering",
            text("14.8V 18Ah", 12, frame((0, 0, 37.4), X, Y), 0.3),
            BLACK,
        ),
    ]


def basic_esc():
    """Blue Robotics Basic ESC, 30 A. 17 x 35 x 9 in heat shrink (k)."""
    return [
        ("", "Basic ESC 30 A", rbox(-17, -8.5, 0, 17, 8.5, 9, 2.5), (0.12, 0.13, 0.15)),
        (
            "Wires",
            "ESC motor wires",
            many(*[cyl((17, y, 4.5), X, 3, 26) for y in (-5, 0, 5)]),
            BLACK,
        ),
        ("Power", "ESC power wire", cyl((-17, -4, 4.5), (-1, 0, 0), 3.2, 24), RED),
        ("Ground", "ESC ground wire", cyl((-17, 4, 4.5), (-1, 0, 0), 3.2, 24), BLACK),
    ]


# Perception

def rplidar_a2m12():
    """Slamtec A2M12: base 76 x 18.6, head 72.5 up to 41, laser plane 31 above the bottom (data
    sheet figure 5-1). Origin: bottom centre, +x forward.
    """
    base = cyl((0, 0, 0), Z, 76, 18.6)
    base = base.makeFillet(1.2, [e for e in base.Edges if e.BoundBox.ZMin > 18 and e.Length > 100])
    head = cyl((0, 0, 19.6), Z, 72.5, 21.4)
    head = head.makeFillet(6, [e for e in head.Edges if e.BoundBox.ZMin > 40 and e.Length > 100])
    slot = rbox(-22, 24, 28, 22, 40, 34, 2.9, Y)
    lenses = many(cyl((-15, 25, 31), Y, 5.6, 8), cyl((13, 25, 31), Y, 9.5, 8))
    return [
        ("Base", "RPLIDAR base", base, BLACK),
        (
            "Head",
            "RPLIDAR rotating head",
            fuse(head.cut(slot), cyl((0, 0, 18.6), Z, 66, 1)),
            (0.17, 0.17, 0.19),
        ),
        ("Lens", "785 nm laser lenses", lenses, (0.35, 0.05, 0.10)),
        ("Text", "RPLIDAR lettering", text("RPLIDAR", 7, at(0, 0, 41), 0.3), (0.75, 0.75, 0.78)),
    ]


def c920():
    """Logitech C920 without its clip: 94 x 24 x 29. Origin: centre of the lens front, looking
    along +x.
    """
    body = rbox(-24, -47, -14.5, 0, 47, 14.5, 13.8, X)
    body = body.makeChamfer(1.5, [e for e in body.Edges if e.BoundBox.XMin > -0.01])
    return [
        ("Body", "C920 body", body, (0.09, 0.09, 0.10)),
        ("Ring", "C920 lens ring", ring((0, 0, 0), X, 25, 15, 1.6), (0.32, 0.33, 0.35)),
        (
            "Glass",
            "C920 lens",
            fuse(cyl((0, 0, 0), X, 15, 0.9), cone((0.9, 0, 0), X, 9, 6, 1.6)),
            (0.05, 0.07, 0.14),
        ),
        (
            "Leds",
            "C920 LEDs",
            many(box(0, -16.5, -5, 0.5, -15.3, 5), box(0, 15.3, -5, 0.5, 16.5, 5)),
            (0.35, 0.65, 1.0),
        ),
        (
            "Text",
            "C920 lettering",
            many(
                text("logitech", 4.2, frame((0, -31, 0), Y, Z), 0.25),
                text("HD 1080p", 3.4, frame((0, 32, 0), Y, Z), 0.25),
            ),
            (0.7, 0.7, 0.72),
        ),
    ]


def camera_pod():
    """Splash-proof housing for a C920 with an acrylic window and a sun hood (k, own design, print
    in ASA). Origin: lens front, looking along +x.
    """
    outer, inner = rbox(-46, -56, -23, 9, 56, 23, 9, X), rbox(-42, -51, -18, 12, 51, 18, 6, X)
    hood = rbox(9, -56, -23, 30, 56, 23, 9, X).cut(
        [rbox(8, -52, -19, 31, 52, 19, 6, X), box(8, -60, -30, 31, 60, 4)]
    )
    ears = many(*[box(-30, y, -34, -12, y + 5, -23) for y in (-22, 17)])
    return [
        ("", "Camera housing", fuse(outer.cut(inner), hood), (0.90, 0.90, 0.88)),
        ("Window", "Acrylic window", rbox(6, -51, -18, 8.5, 51, 18, 6, X), GLASS, 78),
        ("Ears", "Ears of the camera housing", ears, (0.90, 0.90, 0.88)),
        (
            "Gland",
            "Gland USB",
            many(
                *[
                    p[2]
                    for p in moved(
                        gland(12, 4),
                        frame((-46, 30, 0), (0, 1, 0), (0, 0, 1)).multiply(turn((0, 1, 0), 0)),
                    )
                ],
            ),
            ZINC,
        ),
    ]


def here3():
    """CubePilot HERE3: 68 x 68 x 16. Origin: bottom centre, arrow along +x."""
    b = rbox(-34, -34, 0, 34, 34, 16, 22)
    b = b.makeFillet(4, [e for e in b.Edges if e.BoundBox.ZMin > 15.9])
    arrow = prism([(26, 0), (17, 6), (17, -6)], 0.4, at(0, 0, 16))
    return [
        ("", "HERE3", b, BLACK),
        ("Ring", "HERE3 LED ring", ring((0, 0, 15.6), Z, 47, 42, 0.8), (0.55, 0.80, 1.0)),
        (
            "Text",
            "HERE3 lettering",
            many(text("HERE3", 7.5, frame((0, 0, 16), (0, 1, 0), (-1, 0, 0)), 0.4), arrow),
            (0.9, 0.9, 0.9),
        ),
    ]


def ping2():
    """Blue Robotics Ping2 echosounder, looking down. Diameter 46, height 27 (k). Origin: face of
    the transducer, +z up into the hull.
    """
    b = cyl((0, 0, 0), Z, 46, 27)
    b = b.makeFillet(4, [e for e in b.Edges if e.BoundBox.ZMax < 0.1])
    return [
        ("", "Ping2 115 kHz", b, (0.10, 0.10, 0.11)),
        ("Face", "Transducer face", cyl((0, 0, -0.6), Z, 34, 0.7), (0.20, 0.34, 0.58)),
    ]


def anemometer():
    """Three-cup anemometer Renke RS-FSJT-N01, RS485 (k: sizes from pictures). Origin: foot on the
    pole, +z up.
    """
    cups = []
    for k in range(3):
        c = Part.makeSphere(24, V(), Z, -90, 90, 360).cut(Part.makeSphere(22.6)).cut(
            box(-40, 0, -40, 40, 40, 40)
        )
        cups += [
            placed(c, turn((0, 0, 1), 120 * k).multiply(at(72, 0, 92))),
            placed(cyl((10, 0, 92), X, 5, 40), turn((0, 0, 1), 120 * k)),
        ]
    body = fuse(cyl((0, 0, 0), Z, 44, 62), cone((0, 0, 62), Z, 44, 30, 14))
    return [
        ("", "Anemometer body", body, WHITE),
        (
            "Rotor",
            "Three-cup rotor",
            many(cyl((0, 0, 77), Z, 14, 6), cyl((0, 0, 83), Z, 30, 16), *cups),
            WHITE,
        ),
    ]


def wind_vane():
    """Wind vane Renke RS-FXJT-N01, RS485 (k). Origin: foot on the pole, +z up, pointing along +x.
    """
    tail = prism([(-118, 0), (-70, 0), (-52, 40), (-112, 52)], 2, frame((0, 1, 92), X, Z))
    tail2 = prism([(-118, 0), (-70, 0), (-52, -34), (-112, -44)], 2, frame((0, 1, 92), X, Z))
    return [
        (
            "",
            "Wind vane body",
            fuse(cyl((0, 0, 0), Z, 44, 62), cone((0, 0, 62), Z, 44, 26, 14)),
            WHITE,
        ),
        (
            "Rotor",
            "Wind vane fin",
            many(
                cyl((0, 0, 77), Z, 14, 5),
                cyl((0, 0, 82), Z, 24, 20),
                cyl((-112, 0, 92), X, 7, 180),
                cone((68, 0, 92), X, 16, 3, 26),
                tail,
                tail2,
            ),
            WHITE,
        ),
    ]


# Electronics

def _headers(rows, z, colour=BLACK):
    return many(*[box(x0, y0, z, x1, y1, z + 8.5) for x0, y0, x1, y1 in rows])


def jetson_nano():
    """NVIDIA Jetson Nano developer kit: 100 x 80 x 29. Origin: corner of the carrier board, ports
    along the front edge y = 0.
    """
    pcb = rbox(0, 0, 0, 100, 80, 1.6, 3).cut(
        [cyl((x, y, -1), Z, 2.7, 4) for x in (4, 90) for y in (18, 76)]
    )
    fins = fuse(
        box(18, 26, 10, 78, 66, 14),
        *[box(18 + 60 * k / 13 - 0.0, 26, 14, 18 + 60 * k / 13 + 1.6, 66, 29) for k in range(13)],
        box(77, 26, 14, 78, 66, 29),
    )
    usb = many(box(38, -1, 1.6, 52, 17, 17.6), box(55, -1, 1.6, 69, 17, 17.6))
    slots = many(*[box(x, -1.2, z, x + 12, -0.9, z + 5) for x in (39, 56) for z in (3.4, 11)])
    ports = many(
        box(20, 0, 1.6, 36, 21, 15), box(3, 0, 1.6, 17, 12, 13), box(72, 0, 1.6, 88, 14, 8),
        box(90, 1, 1.6, 98, 7, 4.5),
    )
    return [
        ("Pcb", "Jetson Nano carrier board", pcb, PCB_G),
        ("Module", "Jetson Nano module", box(13, 23, 5, 82.6, 68, 6.4), (0.04, 0.22, 0.10)),
        ("Sink", "Jetson heat sink", fins, (0.42, 0.43, 0.45)),
        ("Ports", "Jetson ports", many(usb, ports), (0.72, 0.73, 0.75)),
        ("Slots", "USB slots", slots, (0.1, 0.25, 0.7)),
        ("Pins", "40-pin header", box(90, 20, 1.6, 95, 71, 10), BLACK),
    ]


def pixhawk():
    """Pixhawk 2.4.8: 81.5 x 50 x 15.5. Origin: bottom centre, arrow along +x."""
    b = rbox(-40.75, -25, 0, 40.75, 25, 15.5, 6)
    b = b.makeChamfer(1.2, [e for e in b.Edges if e.BoundBox.ZMin > 15.4])
    arrow = prism(
        [(33, 0), (25, 8), (25, 3.2), (12, 3.2), (12, -3.2), (25, -3.2), (25, -8)],
        0.4,
        at(0, 0, 15.5),
    )
    plugs = many(
        *[
            box(x, y, 9.5, x + 7.5, y + (3 if y > 0 else 3), 15.6)
            for x in (-14, -4, 6, 16)
            for y in (-24.6, 21.6)
        ],
    )
    rail = many(
        *[
            cyl((-37 + 2.54 * r, -17.8 + 2.54 * k, 12), Z, 0.7, 9.5)
            for r in range(3)
            for k in range(15)
        ],
    )
    return [
        ("", "Pixhawk 2.4.8", b, (0.11, 0.11, 0.12)),
        ("Plugs", "DF13 connectors", plugs, (0.85, 0.83, 0.76)),
        ("Rail", "Servo rail", many(box(-38.3, -19.5, 9, -30.6, 19.5, 12.2)), BLACK),
        ("Pins", "Servo rail pins", rail, GOLD),
        (
            "Text",
            "Pixhawk lettering",
            many(arrow, text("Pixhawk", 5.5, frame((-6, 9, 15.5), X, Y), 0.4)),
            (0.9, 0.9, 0.9),
        ),
        ("Led", "Status LED", box(-2, -4, 15.4, 6, 1, 15.8), (0.2, 0.9, 0.5)),
    ]


def arduino_mega():
    """Arduino Mega 2560 R3: 101.5 x 53.3. Origin: corner, USB at x = 0."""
    pcb = prism(
        [(0, 0), (96.5, 0), (99, 2.5), (99, 37), (101.5, 40), (101.5, 51), (99, 53.3), (0, 53.3)],
        1.6,
    )
    rows = [
        (27, 49.6, 47.5, 52.2), (49, 49.6, 69.5, 52.2), (71.5, 49.6, 92, 52.2),
        (27, 1.2, 47.5, 3.8), (50, 1.2, 70.5, 3.8), (72, 1.2, 92.5, 3.8), (93.5, 5, 98.5, 48),
    ]
    return [
        ("Pcb", "Arduino Mega 2560 board", pcb, PCB_T),
        ("Headers", "Mega headers", _headers(rows, 1.6), BLACK),
        ("Usb", "USB-B socket", many(box(-6, 32, 1.6, 10, 44, 12.5)), (0.75, 0.76, 0.78)),
        ("Jack", "DC jack", box(-2, 3.5, 1.6, 11.5, 12.5, 12.5), BLACK),
        (
            "Chip",
            "ATmega2560",
            placed(box(-7, -7, 1.6, 7, 7, 2.7), at(58, 26, 0).multiply(turn((0, 0, 1), 0))),
            BLACK,
        ),
        ("Text", "Mega lettering", text("MEGA 2560", 4, at(74, 14, 1.6), 0.15), WHITE),
    ]


def buck_5v5a():
    """XL4015 step-down module, 5 V 5 A: 54 x 23 x 18 (k). Origin: corner."""
    return [
        ("Pcb", "5 V 5 A buck board", rbox(0, 0, 0, 54, 23, 1.6, 1.5), PCB_B),
        ("Coil", "Inductor", fuse(cyl((29, 11.5, 1.6), Z, 14.5, 11)), (0.80, 0.60, 0.25)),
        (
            "Caps",
            "Capacitors",
            many(cyl((9, 11.5, 1.6), Z, 10, 12), cyl((46, 11.5, 1.6), Z, 10, 12)),
            (0.72, 0.74, 0.76),
        ),
        ("Chip", "XL4015", box(16, 7, 1.6, 23, 16, 6), BLACK),
    ]


def nmos_cutoff():
    """N-MOSFET cut-off module, one per battery branch: 34 x 17 x 12 (k). Origin: corner."""
    return [
        ("Pcb", "NMOS cut-off board", rbox(0, 0, 0, 34, 17, 1.6, 1), PCB_G),
        (
            "Fet",
            "MOSFET",
            many(box(12, 2, 1.6, 22, 11, 4.4), box(12, 11, 1.6, 22, 15, 2.6)),
            BLACK,
        ),
        (
            "Block",
            "Terminal NMOS",
            many(box(0.5, 1, 1.6, 8, 16, 11), box(26, 1, 1.6, 33.5, 16, 11)),
            (0.10, 0.45, 0.20),
        ),
    ]


def power_sense():
    """Blue Robotics Power Sense Module: 24 x 19 x 7. Origin: corner."""
    return [
        ("", "PSM current and voltage sensor", rbox(0, 0, 0, 24, 19, 1.6, 1), (0.10, 0.12, 0.16)),
        (
            "Chip",
            "Current sensor",
            many(box(8, 5, 1.6, 16, 14, 5), box(18, 6, 1.6, 23, 13, 7)),
            BLACK,
        ),
        (
            "Tabs",
            "Terminal PSM",
            many(cyl((-9, 5, 3.5), X, 5.5, 10), cyl((-9, 14, 3.5), X, 5.5, 10)),
            GOLD,
        ),
    ]


def fs_ia10b():
    """FlySky FS-iA10B receiver: 47 x 33.1 x 14.7. Origin: corner."""
    return [
        ("", "FS-iA10B receiver", rbox(0, 0, 0, 47, 33.1, 14.7, 2), (0.12, 0.12, 0.13)),
        ("Pins", "Channel pins", box(38, 2, 4, 47.2, 31, 12), GOLD),
        (
            "Text",
            "FlySky lettering",
            text("FLYSKY 10CH", 4, frame((18, 16.5, 14.7), X, Y), 0.2),
            WHITE,
        ),
    ]


def sik_radio():
    """Holybro SiK telemetry radio 433 MHz: 53 x 28 x 10.7 (k). Origin: corner."""
    return [
        ("", "SiK telemetry radio 433 MHz", rbox(0, 0, 0, 53, 28, 10.7, 3), (0.10, 0.10, 0.11)),
        (
            "Sma",
            "SMA connector",
            many(cyl((53, 14, 5.4), X, 6.2, 9), hexa((53, 14, 5.4), X, 8, 3)),
            GOLD,
        ),
        ("Led", "Radio LED", box(8, 6, 10.6, 11, 9, 10.9), (0.2, 0.9, 0.3)),
    ]


def antenna(length=108):
    """Whip antenna on an SMA bulkhead (k). Origin: foot, +z up."""
    return [
        (
            "",
            "Antenna",
            fuse(cyl((0, 0, 0), Z, 9.5, 22), cone((0, 0, 22), Z, 9.5, 7.5, length - 22)),
            BLACK,
        ),
        ("Nut", "Antenna nut", hexa((0, 0, -3), Z, 10, 3), GOLD),
    ]


def gland(m, wall=1.5):
    """Nickel-plated cable gland. Origin: outer face of the wall, +z outwards; the lock nut is on
    the inside.
    """
    af, d = {12: (15, 12), 16: (20, 16), 20: (24, 20)}[m]
    cap = cyl((0, 0, 7), Z, af + 1, 15)
    cap = cap.makeFillet(af * 0.22, [e for e in cap.Edges if e.BoundBox.ZMin > 21.9])
    b = fuse(
        hexa((0, 0, 0), Z, af, 7), cap, cyl((0, 0, -9 - wall), Z, d - 0.4, 9 + wall)
    ).cut(cyl((0, 0, -20), Z, d * 0.55, 60))
    return [
        (
            "",
            f"Gland M{m}",
            many(b, hexa((0, 0, -4.5 - wall), Z, af, 4.5).cut(cyl((0, 0, -20), Z, d - 0.3, 40))),
            ZINC,
        )
    ]


def sp13():
    """SP13 waterproof connector (k). Origin: outer face of the wall, +z outwards."""
    return [
        (
            "",
            "SP13 connector",
            fuse(hexa((0, 0, 0), Z, 18, 4), cyl((0, 0, 4), Z, 18, 24), cyl((0, 0, 28), Z, 11, 14)),
            (0.10, 0.18, 0.50),
        )
    ]


BOX = (400, 300, 160)


def electronics_box():
    """IP66 polycarbonate box 400 x 300 x 160 with a clear lid (k). Origin: centre of the bottom,
    long side along x.
    """
    length, w, h = BOX
    tub = rbox(-length / 2, -w / 2, 0, length / 2, w / 2, h - 24, 14).cut(
        rbox(-length / 2 + 4, -w / 2 + 4, 4, length / 2 - 4, w / 2 - 4, h, 10)
    )
    rim = rbox(-length / 2 - 3, -w / 2 - 3, h - 32, length / 2 + 3, w / 2 + 3, h - 24, 16).cut(
        rbox(-length / 2 + 4, -w / 2 + 4, h - 40, length / 2 - 4, w / 2 - 4, h, 10)
    )
    lid = rbox(-length / 2 - 3, -w / 2 - 3, h - 22.5, length / 2 + 3, w / 2 + 3, h, 16).cut(
        rbox(-length / 2 + 4, -w / 2 + 4, h - 24, length / 2 - 4, w / 2 - 4, h - 3, 10)
    )
    seal = rbox(-length / 2 + 0, -w / 2 + 0, h - 24, length / 2, w / 2, h - 22.5, 14).cut(
        rbox(-length / 2 + 4, -w / 2 + 4, h - 26, length / 2 - 4, w / 2 - 4, h, 10)
    )
    plate = rbox(-length / 2 + 14, -w / 2 + 14, 9, length / 2 - 14, w / 2 - 14, 11, 6)
    screws = many(
        *[
            pan_screw((a, b, h - 0.2), Z, 5)
            for a in (-length / 2 + 9, 0, length / 2 - 9)
            for b in (-w / 2 + 6, w / 2 - 6)
        ],
    )
    feet = many(
        *[
            rbox(
                sx * (length / 2 - 8) - 22, sy * (w / 2 - 6) - 22, -12, sx * (length / 2 - 8) + 22,
                sy * (w / 2 - 6) + 22, 30, 5,
            ).cut(rbox(-length / 2, -w / 2, 0, length / 2, w / 2, 60, 14))
            for sx in (-1, 1)
            for sy in (-1, 1)
        ],
    )
    return [
        ("Tub", "Electronics box tub", fuse(tub, rim), CASE),
        ("Lid", "Clear lid", lid, SMOKE, 72),
        ("Seal", "Rubber seal", seal, BLACK),
        ("Plate", "Mounting plate", plate, ALU),
        ("Screws", "Lid screws", screws, STEEL),
        ("Feet", "Feet of the box", feet, BLACK),
    ]


# Deck gear

def sidelight(port):
    """LED sidelight with the 112.5 degree screens of COLREG rule 21(b) (k). Origin: back centre,
    light towards +x.
    """
    c, s = (NAVRED, 1) if port else (NAVGREEN, -1)
    body = rbox(-14, -22, -18, 8, 22, 18, 4)
    lens = placed(
        Part.makeCylinder(15, 24, V(0, 0, -12), Z, 112.5), turn((0, 0, 1), 0 if port else -112.5)
    )
    return [
        ("", "Side light housing, " + ("red" if port else "green"), body, BLACK),
        (
            "Lens",
            "Side light lens, " + ("red" if port else "green"),
            placed(lens, at(8, 0, 0)),
            c,
            15,
        ),
        (
            "Screen",
            "112.5 degree screen",
            box(8, -s * 1.5 - 0.75, -14, 26, -s * 1.5 + 0.75, 14),
            BLACK,
        ),
    ]


def all_round_light():
    """All-round white light for a power-driven vessel under 12 m, COLREG rule 23(d) (k). Origin:
    foot, +z up.
    """
    return [
        (
            "",
            "All-round white light base",
            fuse(cyl((0, 0, 0), Z, 48, 14), cyl((0, 0, 14), Z, 40, 5)),
            BLACK,
        ),
        ("Lens", "All-round white light lens", cyl((0, 0, 19), Z, 36, 26), (0.98, 0.98, 0.92), 25),
        ("Cap", "Light cap", cone((0, 0, 45), Z, 42, 26, 8), BLACK),
    ]


def radar_reflector():
    """Tube radar reflector 50 x 585, 'Mobri S-2' type (k). Origin: lower end, +z up."""
    return [
        ("", "Radar reflector", cyl((0, 0, 10), Z, 50, 565), (0.93, 0.93, 0.91)),
        (
            "Caps",
            "Reflector caps",
            many(cyl((0, 0, 0), Z, 53, 14), cyl((0, 0, 571), Z, 53, 14)),
            BLACK,
        ),
    ]


def pole_clamp(d):
    """Printed clamp that holds a pole on a 4040 profile (k). Origin: pole axis, profile face at y
    = -(d / 2 + 6).
    """
    c = fuse(
        ring((0, 0, -14), Z, d + 12, d, 28),
        box(-16, -d / 2 - 6, -14, 16, -d / 2 + 1, 28 - 14).cut(cyl((0, 0, -20), Z, d, 60)),
    )
    return [
        ("", "Pole clamp", c, (0.13, 0.13, 0.14)),
        ("Bolts", "Clamp screws", many(cap_screw((d / 2 + 5, 0, 0), X, 5)), STEEL),
    ]


def grab_handle():
    """Lifting handle, 120 mm (k). Origin: centre, feet on z = 0, along x."""
    return [
        (
            "",
            "Lifting handle",
            many(
                tube([(-60, 0, 0), (-60, 0, 32), (60, 0, 32), (60, 0, 0)], 10, 14),
                *[cyl((x, 0, 0), Z, 20, 3) for x in (-60, 60)],
            ),
            STEEL,
        )
    ]
