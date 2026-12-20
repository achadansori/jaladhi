"""The scenes of the video. Most are film from Gazebo (recordings/) with one plain sentence on it;
a few are charts of real numbers, drawn flat on paper. A scene gets its own time t in seconds; the
timeline is at the end of the file.
"""

import functools
import json
import math
import pathlib
import random
import sys

import cairo
import cv2
import numpy as np

from drawing import (
    ACC, BODY, GREY, H, HEAD, INK, PAPER, SOFT, W, bar, blend, clamp, disc, expo, fill, inout,
    line, mix, move, out, paper, path, rich, ring, seg, smooth, stroke, tag, text, width,
)

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "gazebo"))
from projection import project, rotation  # noqa: E402

# render.py unpacks the film into single pictures there
D, G = (json.loads((HERE / f).read_text()) for f in ("data.json", "data/gwa.json"))
FPS, STILLS = 30, HERE / ".frames"


# Film

@functools.lru_cache(maxsize=6)
def still(name, i):
    q = cv2.imread(str(STILLS / name / f"{i + 1:04d}.jpg"))
    q = np.dstack([q, np.full(q.shape[:2], 255, np.uint8)]).copy()
    return cairo.ImageSurface.create_for_data(q, cairo.FORMAT_RGB24, q.shape[1], q.shape[0]), q


@functools.cache
def shot(name):
    z = np.load(HERE / "recordings" / f"{name}.npz")
    return {k: z[k] for k in z.files}


def at(name, t):
    return min(int(t * FPS + 0.01), len(shot(name)["tau"]) - 1)


def film(c, name, t):
    s = still(name, at(name, t))[0]
    c.save()
    c.scale(W / s.get_width(), H / s.get_height())
    c.set_source_surface(s)
    c.paint()
    c.restore()


def spot(name, t, pts):
    """Pixels of points of the world."""
    z = shot(name)
    return project(z["cam"][at(name, t)], float(z["fov"]), np.array(pts, float))


def where(name, thing, t):
    return shot(name)[thing][at(name, t)]


def trace(c, name, t, pts, z=0.05):
    """A line on the water; points behind the camera are left out."""
    c.new_path()
    on = False
    for x, y, d in spot(name, t, [(px, py, z) for px, py in pts]) if len(pts) else ():
        if d < 2:
            on = False
            continue
        if on:
            c.line_to(x, y)
        else:
            c.move_to(x, y)
        on = True


def onboard(name, thing, t, pts):
    """Of points fixed to a vessel."""
    q = where(name, thing, t)
    return spot(name, t, np.array(pts, float) @ rotation(*q[3:]).T + q[:3])


# Words
SIZE, TOP, TALL, IN = 112, 78, 150, 28


def fit(s):
    return min(SIZE, SIZE * 1650 / width(s.replace("*", ""), SIZE))


def cap(c, s, t, t0=0.0, t1=1e9, row=0, x=100 - IN, col=PAPER, letters=INK):
    """One plain sentence on a strip of paper."""
    if not t0 <= t < t1:
        return
    w, y = width(s.replace("*", ""), SIZE) + 2 * IN, TOP + row * (TALL + 12)
    c.save()
    c.rectangle(x, y, w * expo(seg(t, t0 - 0.03, t0 + 0.27)), TALL)
    c.clip()
    bar(c, x, y, w, TALL, col)
    rich(c, s, x + IN, y + 113, SIZE, 1, letters)
    c.restore()


def head(c, s, t, t0=0.0, t1=1e9):
    """The same place on a chart, where everything is paper."""
    if t0 <= t < t1:
        a = out(seg(t, t0, t0 + 0.18))
        rich(c, s, 100, TOP + 113, fit(s), a)


def sheet(c, p, s=""):
    """The strip opens to a sheet of paper that covers the picture (p = 1) or closes again (p = 0).
    """
    w = width(s.replace("*", ""), SIZE) + 2 * IN
    x, y, w, h = (mix(a, b, p) for a, b in zip((100 - IN, TOP, w, TALL), (0, 0, W, H)))
    bar(c, x, y, w, h, PAPER)


def chart(c, t, before, s):
    if t < 0.3:
        film(c, before, 99)
        sheet(c, inout(t / 0.3), s)
    else:
        paper(c)


def back(c, t, s):
    if t < 0.3:
        sheet(c, 1 - inout(t / 0.3), s)


def small(c, s, t, col=PAPER):
    text(c, s, 100, 1040, 40, col, out(seg(t, 0.2, 0.5)), BODY)


def source(c, s, t):
    small(c, "Source: " + s, t, GREY)


SIM = "Simulation (Gazebo)"


# 1. the vessel

def opening(c, t):
    film(c, "opening", t)
    cap(c, "This boat has *no crew.*", t, -1, 1.6)
    cap(c, "It looks for *wind.* Why?", t, 1.5)
    small(c, SIM, t)


# 2. it gets hotter
YEARS, TEMP = D["years"], D["temperature"]
N = len(YEARS)
PITCH, BASE = 1720 / N, 936
COLD = min(TEMP) - 0.05


def year_bar(i):
    h = (TEMP[i] - COLD) * 368
    return 100 + i * PITCH, BASE - h, PITCH * 0.8, h


def climate(c, t):
    chart(c, t, "opening", "Earth keeps getting *hotter.*")
    n = seg(t, 0.2, 1.25) * (N + 12)
    late = smooth(seg(t, 1.35, 1.6))
    for i in range(N):
        p = expo((n - i) / 9)
        if p <= 0:
            break
        x, y, w, h = year_bar(i)
        bar(
            c,
            x,
            BASE - h * p,
            w,
            h * p,
            blend("#93a0a7", ACC, late) if YEARS[i] >= 2015 else blend("#93a0a7", "#c3ccd0", late),
        )
    g = out(seg(t, 0.2, 0.4))
    line(c, 100, BASE, 1820, BASE, INK, 4, g)
    text(c, "1880", 100, 1006, 64, GREY, g)
    text(c, "2025", 1820, 1006, 64, GREY, g, HEAD, 1)
    tag(c, "The 11 hottest years", 100 + (N - 11) * PITCH - 26, 372, t, 1.4, 84, ACC, anchor=1)
    head(c, "Earth keeps getting *hotter.*", t)
    text(c, "Source: NASA, WMO", 960, 1040, 40, GREY, g, BODY, 0.5)


# 3. because of energy
STEP = (1720 - 40) / 100


def slice_of(j):
    return 100 + j * STEP + 40 * (j >= 77), 330, STEP - 2.6, 420


def energy(c, t):
    paper(c)
    p = move(t, 0.0, 0.55)
    q = out(seg(t, 0.55, 0.8))
    for i in range(N if p < 1 else 100):
        j = min(99, i * 100 // N) if p < 1 else i
        b = slice_of(j)
        hot = j < 77
        if p < 1:
            a = year_bar(i)
            e = inout(clamp(p * 1.35 - 0.35 * i / N))
            bar(
                c,
                *(mix(a[k], b[k], e) for k in range(4)),
                blend(ACC if YEARS[i] >= 2015 else "#c3ccd0", ACC if hot else SOFT, e),
            )
        else:
            bar(c, *b, ACC if hot else SOFT)
    # the 100 slices close up
    for j, n, col in ((0, 77, ACC), (77, 23, SOFT)):
        bar(c, slice_of(j)[0], 330, n * STEP - 2.6, 420, col, q)
    text(c, "77%", 140, 330 + 300, 260, PAPER, q)
    text(c, "of greenhouse gases", 160 + width("77%", 260), 330 + 300, 84, PAPER, q)
    tag(c, "Electricity, transport, factories", 100, 850, t, 0.6, 78, INK)
    tag(c, "The rest", slice_of(77)[0], 850, t, 0.7, 78, GREY)
    head(c, "The main cause: *energy.*", t)
    source(c, "WRI", t)


# 4. wind

def wind_farm(c, t):
    s = "Wind is *clean* energy."
    film(c, "wind_farm", t)
    back(c, t, s)
    cap(c, s, t, -1)
    small(c, SIM, t)


# 5. one dot in a thousand
DOTS = np.array(D["map"])
MX, MY = 112 + (DOTS[:, 0] - 95) * 36.8, 288 + (6 - DOTS[:, 1]) * 36.8
ONE = D["wind_farm_dot"]
DARK, PALE = "#24506c", "#c9d2d6"


def wave(i, t, t0, d):
    """From west to east."""
    return seg(t, t0 + d * (MX[i] - 100) / 1720, t0 + d * (MX[i] - 100) / 1720 + 0.22)


def one_dot(c, t):
    s = "Indonesia uses only *0.1%* of its wind."
    chart(c, t, "wind_farm", s)
    late = smooth(seg(t, 1.05, 1.35))
    for i in range(1000):
        if i != ONE or not late:
            disc(c, MX[i], MY[i], 6.8 * out(wave(i, t, 0.2, 0.5)) + 0.01, blend(DARK, PALE, late))
    if late:
        x, y = MX[ONE], MY[ONE]
        disc(c, x, y, mix(6.8, 19, expo(seg(t, 1.1, 1.5))), ACC)
        u = (t - 1.1) % 0.9 / 0.9
        ring(c, x, y, 19 + 60 * u, ACC, 5, 1 - u)
    head(c, s, t)
    source(c, "ESDM, National Energy Council", t)


# 6. seven dots in a thousand
# 0.7 % of the land has 5.8 m/s or more; the provinces are right, the place inside them is not
# measured
GOOD = (
    698,
    475,
    *(
        min(range(1000), key=lambda i: math.dist(D["map"][i], q))
        for q in ((138.6, -8.0), (140.6, -8.6))
    ),
    867,
    618,
    583,
)


def seven_dots(c, t):
    paper(c)
    head(c, "On land, *few* places are windy enough.", t)
    source(c, "Global Wind Atlas, 100 m above ground", t)
    for i in sorted(range(1000), key=GOOD.__contains__):
        w = wave(i, t, 0.35, 0.8)
        good = i in GOOD
        if good:
            q = expo(w)
            disc(c, MX[i], MY[i], mix(6.8, 19, q), blend(PALE, ACC, q))
            if 0 < w < 1 or t > 1.4:
                ring(c, MX[i], MY[i], 19 + 50 * seg(t, 1.6, 2.2), ACC, 5, 1 - seg(t, 1.6, 2.2))
        else:
            b = math.sin(math.pi * w)
            disc(
                c,
                MX[i],
                MY[i],
                mix(19 if i == ONE else 6.8, 6.8, seg(t, 0.0, 0.3)) + 3 * b,
                blend(ACC if i == ONE and t < 0.15 else PALE, DARK, b),
            )


# 7. a bit less wind

def turbines(c, t):
    s = "At sea, the wrong spot *loses money.*"
    film(c, "turbines", t)
    back(c, t, s)
    cap(c, s, t, -1)
    small(c, SIM, t)
    for k, (name, t0, p, wind) in enumerate(
        (("t1_rotor", 0.45, 1.0, "wind 7 m/s"), ("t2_rotor", 1.25, (6 / 7) ** 3, "wind 6 m/s"))
    ):
        g = out(seg(t, t0, t0 + 0.25))
        q = inout(seg(t, t0 + 0.1, t0 + 0.75))
        if not g:
            continue
        x = spot("turbines", t, [where("turbines", name, t)[:3]])[0, 0] + 345
        y0, y1, w = 470, 740, 62
        col = ACC if k else INK
        bar(c, x - w / 2, y1 - (y1 - y0) * p * q, w, (y1 - y0) * p * q, col)
        c.rectangle(x - w / 2, y0, w, y1 - y0)
        stroke(c, INK, 6, g)
        text(c, "power", x, 326, 62, INK, g, HEAD, 0.5)
        text(c, f"{round(100 * p * q)}%", x, 446, 112, col, g, HEAD, 0.5)
        text(c, wind, x, 816, 68, INK, g, HEAD, 0.5)


# 8. the mast, and the vessel at its foot

def mast(c, t):
    film(c, "mast", t)
    cap(c, "One wind mast at sea: *€10 million.*", t, 0.0, 2.75)
    cap(c, "So send *Jaladhi* first.", t, 2.65)
    small(c, SIM + (". Cost: Carbon Trust" if t < 2.6 else ""), t)


# 9. wind and depth
WIND = G["point"]["v10"]
X_WIND = -0.6885
DEPTH = 37
BLUES = ("#7fb6cd", "#5596b5", "#34769b", "#1f587e")
SAND = "#d8c596"
DIVE = 2.4
_r = random.Random(4)
GUSTS = [
    (_r.uniform(30, 540), _r.random(), _r.uniform(150, 360), _r.uniform(0.75, 1.25))
    for _ in range(30)
]


def measuring(c, t):
    film(c, "measuring", t)
    near = 1 - seg(t, 2.15, 2.4)
    # wind from the left, at the speed it has against a camera that moves with the vessel
    for y, u, long_, k in GUSTS:
        x = (u * 2600 + (WIND - 1.5) * 445 * k * t) % 2600 - 500
        line(c, x, y, x + long_, y, PAPER, 5, 0.85 * near * out(seg(t, 0.15, 0.5)))
    if t < DIVE:
        g = out(seg(t, 0.55, 0.8))
        x, y = onboard("measuring", "jaladhi", t, [(X_WIND, 0.2, 1.0)])[0, :2]
        s = f"{WIND:.1f} m/s"
        w = width(s, 120) + 2 * IN
        z = max(y, TOP + TALL + 90)
        ring(c, x, y, 58, ACC, 7, g)
        path(c, [(100 - IN + w, z), (x - 58 - abs(z - y), z), (x - 56, y + (z > y) * 14)])
        stroke(c, ACC, 7, g)
        bar(c, 100 - IN, z - 78, w, 156, ACC, g)
        text(c, s, 100, z + 42, 120, PAPER, g)
    else:
        x, y, d = spot("measuring", t, [(*where("measuring", "jaladhi", t)[:2], 0)])[0]
        k = 960 / math.tan(float(shot("measuring")["fov"]) / 2) / d
        top = mix(H + 10, y, expo(seg(t, DIVE, DIVE + 0.3)))

        def level(m):
            return top + m * k

        top += 3
        edge = [
            (i, top + 5 * math.sin(i / 60 + 5 * t) + 3 * math.sin(i / 23 - 7 * t))
            for i in range(-10, W + 21, 10)
        ]
        path(c, edge + [(W + 20, H + 9), (-10, H + 9)], True)
        fill(c, BLUES[0])
        for m, col in zip((10, 20, 30), BLUES[1:]):
            if level(m) < H:
                bar(c, 0, level(m), W, max(0, H - level(m) + 9), col)
        if level(DEPTH) < H:
            bar(c, 0, level(DEPTH), W, H, SAND)
        path(c, edge)
        stroke(c, PAPER, mix(7, 3, seg(t, 2.8, 3.5)))
        q = seg(t, 3.45, 3.95)
        half = math.tan(math.radians(12.5))
        if q:  # the echo sounder: 25 degrees wide, down and back
            path(
                c,
                [
                    (x, y),
                    (x - half * DEPTH * k * q, y + DEPTH * k * q),
                    (x + half * DEPTH * k * q, y + DEPTH * k * q),
                ],
                True,
            )
            fill(c, PAPER, 0.22)
            for n in range(4):
                u = t - 3.45 - 0.13 * n - (1.0 if t > 4.45 + 0.13 * n else 0)
                u = u / 0.5
                if 0 < u < 2:
                    r = DEPTH * k * (u if u < 1 else 2 - u)
                    c.new_path()
                    c.arc(
                        x,
                        y,
                        max(r, 1),
                        math.pi / 2 - math.radians(12.5),
                        math.pi / 2 + math.radians(12.5),
                    )
                    stroke(c, PAPER if u < 1 else ACC, 7)
            x1 = x + 250
            line(c, x1, y + 6, x1, y + DEPTH * k * q, PAPER, 7)
            line(c, x1 - 26, y + 6, x1 + 26, y + 6, PAPER, 7)
            line(c, x1 - 26, y + DEPTH * k * q, x1 + 26, y + DEPTH * k * q, PAPER, 7)
            text(c, f"{round(DEPTH * q)} m", x1 + 50, y + DEPTH * k / 2 + 60, 190, PAPER)
        # there it is
        g = out(seg(t, 3.3, 3.5))
        path(c, [(x, y - 48), (x - 20, y - 84), (x + 20, y - 84)], True)
        fill(c, ACC, g)
    cap(c, "It measures the *wind…*", t, 0.0, DIVE + 0.1)
    cap(c, "…and the *depth.*", t, DIVE)
    small(
        c,
        SIM + (". Wind: Global Wind Atlas" if t < DIVE else ". Depth: GEBCO"),
        t,
        INK if t > DIVE and level(DEPTH) < 1000 else PAPER,
    )


# 10. what its camera sees
BOXES = json.loads((HERE / "recordings/camera.json").read_text())
TRACK = D["tracks"]


def strip(c, s, x, y, a=1.0, col=ACC, size=66):
    w = width(s, size) + 32
    bar(c, x, y - size * 1.08, w, size * 1.34, col, a)
    text(c, s, x + 16, y, size, PAPER, a)
    return w


def corners(c, x0, y0, x1, y1, col=ACC, w=8, a=1.0):
    arm = min(x1 - x0, y1 - y0) * 0.32
    for x, y, u, v in (
        (x0, y0, arm, arm), (x1, y0, -arm, arm), (x0, y1, arm, -arm), (x1, y1, -arm, -arm)
    ):
        path(c, [(x + u, y), (x, y), (x, y + v)])
        stroke(c, col, w, a, cap=cairo.LINE_CAP_SQUARE)


def camera(c, t):
    film(c, "camera", t)
    i = at("camera", t)
    q = [b for b in BOXES[i] if b[0] == "boat"]
    p = expo(seg(t, 0.35, 0.75))
    if q and p > 0:
        x0, y0, x1, y1 = (
            sum(BOXES[j][0][n] for j in range(max(0, i - 2), i + 3))
            / len(range(max(0, i - 2), i + 3))
            for n in (2, 3, 4, 5)
        )
        corners(
            c, mix(60, x0 - 14, p), mix(60, y0 - 14, p), mix(W - 60, x1 + 14, p),
            mix(H - 60, y1 + 14, p),
        )
        if t > 0.7:
            T, m = zip(*TRACK["fishing_boat"])
            strip(
                c,
                f"boat, {np.interp(shot('camera')['T'][i], T, m):.0f} m",
                x0 - 18,
                y0 - 38,
                out(seg(t, 0.7, 0.85)),
            )
    cap(c, "Its camera *spots* other boats.", t)
    small(c, SIM + ", view from Jaladhi, 2× speed", t)


# 11. far and near
SWITCH = 1.5


def sensors(c, t):
    film(c, "sensors", t)
    x, y, _, _, _, a = where("sensors", "jaladhi", t)
    z = shot("sensors")

    def flat(pts):
        return [tuple(q[:2]) for q in spot("sensors", t, [(px, py, 0.1) for px, py in pts])]

    if t < SWITCH:
        r = 90 * inout(seg(t, 0.15, 0.95))
        fan = [a + math.radians(35.2) * u for u in np.linspace(-1, 1, 25)]
        if r > 1:
            path(
                c, flat([(x, y)] + [(x + r * math.cos(f), y + r * math.sin(f)) for f in fan]), True
            )
            fill(c, PAPER, 0.22, keep=True)
            stroke(c, PAPER, 5, 0.9)
        g = out(seg(t, 0.75, 0.95))
        q = spot(
            "sensors",
            t,
            np.array([(px, b, h) for px in (-5.9, 6.0) for b in (-1.7, 1.7) for h in (0, 3.0)])
            @ rotation(*where("sensors", "fishing_boat", t)[3:]).T
            + where("sensors", "fishing_boat", t)[:3],
        )
        x0, y0, x1, y1 = *q.min(0)[:2], *q.max(0)[:2]
        if g:
            corners(c, x0 - 14, y0 - 10, x1 + 14, y1 + 10, a=g)
            strip(
                c,
                f"{np.interp(z['T'][at('sensors', t)], *zip(*TRACK['far'])):.0f} m",
                x1 + 40,
                y1 + 4,
                g,
                size=84,
            )
    else:
        u = t - SWITCH
        bx, by = where("sensors", "buoy", t)[:2]
        full = [2 * math.pi * k / 180 for k in range(181)]
        r = 12 * out(seg(u, 0.0, 0.35))
        path(c, flat([(x + r * math.cos(f), y + r * math.sin(f)) for f in full]), True)
        fill(c, PAPER, 0.14, keep=True)
        stroke(c, ACC, 7)
        for n in range(150):  # the laser turns; a beam ends at the ring or on the buoy
            f = a + math.pi - 2 * math.pi * n / 150
            age = (u * 1.7 - n / 150) % 1.0
            if u * 1.7 < n / 150:
                continue
            ux, uy = math.cos(f), math.sin(f)
            s = (bx - x) * ux + (by - y) * uy
            off = abs((bx - x) * uy - (by - y) * ux)
            hit = s > 0 and off < 0.6
            e = s - math.sqrt(0.36 - off * off) if hit else 12.0
            p, q = spot(
                "sensors", t, [(x, y, 0.75), (x + e * ux, y + e * uy, 0.5 if hit else 0.1)]
            )[:, :2]
            if hit:
                line(c, *p, *q, ACC, 5, 0.9)
                disc(c, *q, 9, PAPER)
            elif age < 0.10:
                line(c, *p, *q, PAPER, 4, 0.8 * (1 - age / 0.10))
            else:
                disc(c, *q, 4.5, PAPER, 0.9 - 0.5 * age)
        g = out(seg(u, 0.55, 0.75))
        q = spot("sensors", t, [(bx, by, 1.0)])[0]
        strip(
            c,
            f"{np.interp(z['T'][at('sensors', t)], *zip(*TRACK['near'])):.0f} m",
            q[0] + 78,
            q[1] + 40,
            g,
            size=84,
        )
    cap(c, "Cameras see *far.*", t, 0.0, SWITCH + 0.1)
    cap(c, "*LiDAR* feels close.", t, SWITCH)
    small(c, SIM, t)


# 12. it steers away

def avoiding(c, t):
    film(c, "avoiding", t)
    z = shot("avoiding")
    i = at("avoiding", t)
    own, other = z["jaladhi"][i], z["fishing_boat"][i]
    warn = 1 - seg(t, 1.6, 1.9)
    g = out(seg(t, 0.1, 0.4))
    c.save()
    c.rectangle(0, 0, W, 985)
    c.clip()

    def flat(pts):
        return [tuple(q[:2]) for q in spot("avoiding", t, [(px, py, 0.05) for px, py in pts])]

    x0 = z["jaladhi"][0, 0]
    x1 = mix(x0, 77, seg(t, 0.15, 0.55))
    trace(c, "avoiding", t, [(px, 0) for px in np.linspace(x0, x1, 40)])
    stroke(c, PAPER, 7, 0.95 * mix(0.75, 1, warn), dash=[20, 16])
    if other[1] < -1:
        path(c, flat([(78, other[1] + 7), (78, max(other[1] + 7.1, 0))]))
        stroke(c, PAPER, 7, 0.95 * g * warn, dash=[20, 16])
    x, y = flat([(77.5, 0)])[0]
    q = out(seg(t, 0.5, 0.7)) * mix(0.0, 1.0, warn)
    if q > 0:
        u = (t - 0.5) % 0.5 / 0.5
        ring(c, x, y, 34 + 60 * u, ACC, 8, (1 - u) * q)
        for s in (-1, 1):
            line(c, x - s * 30, y - 30, x + s * 30, y + 30, ACC, 14, q)
    k = z["jaladhi"][:i + 1, :2]
    trace(c, "avoiding", t, k[np.hypot(*(k - own[:2]).T) > 1.6])
    stroke(c, ACC, 9, cap=cairo.LINE_CAP_ROUND)
    c.restore()
    far = 1 - seg(t, 3.0, 3.5)
    for s, k, dx, dy in (("Jaladhi", own, 40, 20), ("fishing boat", other, 62, -34)):
        px, py = flat([k[:2]])[0]
        ring(c, px, py, 44, PAPER, 5, g * far)
        text(c, s, px + dx + 16, py + dy, 70, PAPER, g * warn)
    cap(c, "Crash ahead…", t, 0.0, 1.7)
    cap(c, "…so it steers away *by itself.*", t, 1.6)
    small(c, SIM + ", 10× speed", t)


# 13. four hundred times
RUNS = [d is None for d in D["random"]["without"]]
BLUE2 = "#2f78a6"


def random_runs(c, t):
    s = "400 test runs. *Zero* crashes."
    chart(c, t, "avoiding", s)
    o = random.Random(4)
    g = out(seg(t, 0.22, 0.45))
    for k, x0 in enumerate((100, 1016)):
        for n in range(400):
            x, y = x0 + 16 + (n % 25) * 32.2, 318 + (n // 25) * 32.2
            h = o.random()
            w = expo(seg(t, (0.45, 1.15)[k] + 0.4 * h, (0.45, 1.15)[k] + 0.4 * h + 0.2))
            bad = k == 0 and RUNS[n]
            disc(c, x, y, 13 * g, blend(SOFT, ACC if bad else BLUE2, w))
        text(c, ("Self-steering off", "Self-steering on")[k], x0, 908, 62, INK, g)
        q = expo(seg(t, (0.55, 1.3)[k], (0.55, 1.3)[k] + 0.4))
        v = sum(RUNS) if k == 0 else 0
        text(c, f"{round(v * q)} crashes", x0 + 804, 908, 78, ACC if k == 0 else BLUE2, g, HEAD, 1)
    head(c, s, t)
    source(c, "Jaladhi simulator, random encounters", t)


# 14. first the wind, then the turbines

def ending(c, t):
    s = "Find the *wind* first."
    film(c, "ending", t)
    back(c, t, s)
    cap(c, s, t, -1)
    cap(c, "Then build.", t, 0.75, row=1)
    cap(c, "Jaladhi", t, 1.5, row=2, col=ACC, letters=PAPER)
    small(c, SIM, t)


# Timeline
SCENES = [
    (opening, 3.0), (climate, 2.5), (energy, 2.0), (wind_farm, 2.0), (one_dot, 2.5),
    (seven_dots, 3.0), (turbines, 3.5), (mast, 5.0), (measuring, 5.0), (camera, 3.0),
    (sensors, 3.0), (avoiding, 5.0), (random_runs, 2.5), (ending, 3.5),
]
STARTS = [sum(d for _, d in SCENES[:i]) for i in range(len(SCENES))]
LENGTH = sum(d for _, d in SCENES)


def frame(c, t):
    i = max(k for k, a in enumerate(STARTS) if a <= t + 1e-9)
    SCENES[i][0](c, t - STARTS[i])
