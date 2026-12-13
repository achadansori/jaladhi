#!/usr/bin/env python3
"""Random encounters without Gazebo: how often does Jaladhi pass clear, and does it keep the rules?

Every case is laid out so that the vessels would meet within a few metres if nobody acted, and the
other vessel never gives way. That is harder than real traffic, where the give-way vessel usually
does its part. Sea state, vessel, course, speed and things lying in the water are drawn at random.

    python3 uji/monte_carlo.py --n 200
    python3 uji/monte_carlo.py --n 200 --tanpa --nama tanpa

--survei  a whole survey of 3 to 5 lines instead of one straight line, with 2 to 4 vessels on the
          way: does it come back to every waypoint?
--belok   one other vessel passes within 25 m of Jaladhi and alters course by 15 to 75 degrees on
          the way
--sensor  only these sensors, for example depan,lidar
"""

import argparse
import json
import math
import os
import pathlib
import time
from concurrent.futures import ProcessPoolExecutor

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402

import cepat  # noqa: E402
from jaladhi_control import colreg, vision  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
SPEEDS = {"perahu": (0.8, 3.2), "jukung": (0.5, 2.2), "tunda": (1.5, 3.4)}  # m/s
CRUISE, LEG = 1.5, 210.0
CLEAR, CLEAR_STILL = 5.0, 2.0  # wanted water between the hulls m


def case(seed):
    """Vessels that would meet Jaladhi on its line if nobody did anything."""
    g = np.random.default_rng(7919 * seed + 13)
    crafts = []
    for i in range(1 if g.random() < 0.7 else 2):
        model = str(g.choice(["perahu", "perahu", "jukung", "tunda"]))
        v = g.uniform(*SPEEDS[model])
        course = g.uniform(-math.pi, math.pi)
        while (
            abs(course) < math.radians(60)
            and abs(v * math.cos(course) - CRUISE) < 0.5
            and abs(v * math.sin(course)) < 0.6
        ):
            # side by side with the same speed: they would never meet
            course = g.uniform(-math.pi, math.pi)
        meet = g.uniform(45, 85) + 25 * i
        x, y = CRUISE * meet + g.uniform(-5, 5), g.uniform(-5, 5)
        c, s = math.cos(course), math.sin(course)
        crafts.append(
            dict(
                name=f"kapal{i + 1}",
                model=model,
                x=x - v * c * meet,
                y=y - v * s * meet,
                yaw=course,
                speed=v,
                route=[(x + 400 * c, y + 400 * s, v)],
            )
        )
    start = [(q["x"], q["y"]) for q in crafts]
    if len(crafts) == 2 and math.dist(*start) < 25 or any(math.hypot(*p) < 25 for p in start):
        return case(seed + 100000)
    for i in range(int(g.choice([0, 0, 1, 2]))):
        model = str(
            g.choice(
                ["pelampung_merah", "pelampung_hijau", "pelampung_tambat", "jukung", "perahu"]
            )
        )
        crafts.append(
            dict(
                name=f"diam{i + 1}", model=model, x=g.uniform(40, 170), y=g.uniform(-30, 30),
                yaw=g.uniform(-3, 3), speed=0.0,
            )
        )
    return dict(
        label=f"acak {seed}",
        sea=str(g.choice(["datar", "selat_tenang", "selat_ombak", "jawa"])),
        start=(0, 0, 0.0),
        route=[(LEG, 0)],
        chart=[],
        crafts=crafts,
    )


def survey(seed):
    """Survey lines to and fro, vessels that would meet Jaladhi somewhere on them, and things lying
    in the water.
    """
    g = np.random.default_rng(104729 * seed + 71)
    length = g.uniform(80, 150)
    gap = g.uniform(15, 35)
    n = int(g.integers(3, 6))
    side = float(g.choice([-1, 1]))
    route, x = [], 0.0
    for i in range(n):
        x = length - x
        route += [(x, side * gap * i), (x, side * gap * (i + 1))]
    route.pop()
    p = np.array([(0.0, 0.0), *route])
    far = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    crafts = []
    for i in range(int(g.integers(2, 5))):
        model = str(g.choice(["perahu", "perahu", "jukung", "tunda"]))
        v = g.uniform(*SPEEDS[model])
        course = g.uniform(-math.pi, math.pi)
        meet = g.uniform(45, far[-1] / CRUISE - 15)
        x, y = (np.interp(CRUISE * meet, far, p[:, k]) + g.uniform(-5, 5) for k in (0, 1))
        c, s = math.cos(course), math.sin(course)
        crafts.append(
            dict(
                name=f"kapal{i + 1}",
                model=model,
                x=x - v * c * meet,
                y=y - v * s * meet,
                yaw=course,
                speed=v,
                route=[(x + 400 * c, y + 400 * s, v)],
            )
        )
    start = [(q["x"], q["y"]) for q in crafts]
    if (
        any(math.dist(a, b) < 25 for i, a in enumerate(start) for b in start[:i])
        or any(math.hypot(*q) < 30 for q in start)
    ):
        return survey(seed + 100000)
    for i in range(int(g.choice([0, 1, 1, 2]))):
        model = str(
            g.choice(
                ["pelampung_merah", "pelampung_hijau", "pelampung_tambat", "jukung", "perahu"]
            )
        )
        crafts.append(
            dict(
                name=f"diam{i + 1}",
                model=model,
                x=g.uniform(20, length - 5),
                y=side * g.uniform(-10, gap * (n - 1) + 10),
                yaw=g.uniform(-3, 3),
                speed=0.0,
            )
        )
    return dict(
        label=f"survei acak {seed}",
        sea=str(g.choice(["datar", "selat_tenang", "selat_ombak", "jawa"])),
        start=(0, 0, 0.0),
        route=[(float(a), float(b)) for a, b in route],
        chart=[],
        crafts=crafts,
        nominal=float(far[-1] / CRUISE),
    )


def turning(seed):
    """One vessel that alters course on the way, sometimes only then towards Jaladhi."""
    g = np.random.default_rng(6101 * seed + 7)
    model = str(g.choice(["perahu", "perahu", "jukung", "tunda"]))
    v = g.uniform(*SPEEDS[model])
    course = g.uniform(-math.pi, math.pi)
    meet = g.uniform(45, 85)
    off = g.uniform(-25, 25)
    x = CRUISE * meet - off * math.sin(course) - v * math.cos(course) * meet
    y = off * math.cos(course) - v * math.sin(course) * meet
    if math.hypot(x, y) < 30:
        return turning(seed + 100000)
    when = g.uniform(5, 45)
    after = course + float(g.choice([-1, 1])) * math.radians(g.uniform(15, 75))
    xt, yt = x + v * math.cos(course) * when, y + v * math.sin(course) * when
    return dict(
        label=f"belok {seed}",
        sea=str(g.choice(["datar", "selat_tenang", "selat_ombak", "jawa"])),
        start=(0, 0, 0.0),
        route=[(LEG, 0)],
        chart=[],
        crafts=[
            dict(
                name="kapal1",
                model=model,
                x=x,
                y=y,
                yaw=course,
                speed=v,
                route=[(xt, yt, v), (xt + 400 * math.cos(after), yt + 400 * math.sin(after), v)],
            )
        ],
    )


def rule(r, k):
    """Checks the rule for craft k with the true motion. Returns the rule and what was broken (None
    if nothing).
    """
    a = r.log
    own = np.column_stack([a[:, 1:4], a[:, 4]])
    other = np.array([v[0][k] for v in r.view])
    v = np.array([1.5, 0.0]) - other[0, 3] * np.array(
        [math.cos(other[0, 2]), math.sin(other[0, 2])]
    )
    near = np.nonzero(np.hypot(*(own[:, :2] - other[:, :2]).T) < 90)[0]
    if not len(near):
        return colreg.FREE, None
    i = int(near[0])
    role = colreg.situation((own[i, 0], own[i, 1], 0.0, CRUISE), tuple(other[i]))
    room = a[:, 8 + k]
    j = int(np.argmin(room))
    dx, dy = other[:, 0] - own[:, 0], other[:, 1] - own[:, 1]
    c, s = np.cos(other[:, 2]), np.sin(other[:, 2])
    ahead, side = -(dx * c + dy * s), -(dy * c - dx * s)  # Jaladhi seen from the other
    act = (np.abs(a[:, 5]) > 1e-6) | (a[:, 6] < 0.99)
    if role == colreg.HEAD_ON:
        if side[j] < 0 and room[j] < 25:
            return role, "berpapasan di sisi kanan"
    elif role == colreg.GIVE_WAY:
        cross = np.nonzero(np.diff(np.sign(side)) != 0)[0]
        if any(0 < ahead[q] < 30 for q in cross):
            return role, "memotong di depan haluan"
    elif role in (colreg.STAND_ON, colreg.OVERTAKEN):
        # time to the closest approach if both went straight on, at the moment of the first own
        # action
        q = np.nonzero(act[i:j])[0]
        if len(q):
            q = i + int(q[0])
            t, _ = colreg.approach(dx[q], dy[q], -v[0], -v[1])
            if t > 40:
                return role, f"bertindak {t:.0f} s sebelum titik terdekat"
        # Rule 17c is about a vessel on the own port side; when it has crossed the bow, port is the
        # way round its stern
        port = colreg.wrap(np.arctan2(dy, dx) - a[:, 3]) > 0
        if role == colreg.STAND_ON and ((a[:, 5] > 0.01) & port)[i:j].any():
            return role, "belok ke kiri untuk kapal di kiri"
    # Rules 8d, 13a, 14a and 16: keep well clear
    if role in (colreg.HEAD_ON, colreg.GIVE_WAY, colreg.OVERTAKING) and room[j] < CLEAR:
        return role, "tidak memberi ruang"
    return role, None


def one(job):
    seed, avoid, sensors, kind = (*job, "")[:4]
    lines = kind == "survei"
    q = {"": case, "survei": survey, "belok": turning}[kind](seed)
    r = cepat.Run(q, seed=seed, avoid=avoid, sensors=sensors).run(
        limit=2.5 * q["nominal"] + 150 if lines else 300.0
    )
    a = r.log
    room = a[:, 8:].min(0)
    moving = [k for k, c in enumerate(q["crafts"]) if c["speed"] > 0]
    out = dict(
        seed=seed,
        laut=q["sea"],
        waktu=round(float(a[-1, 0]), 1),
        selesai=bool(r.nav.route.done),
        kapal=[],
        simpang=round(float(np.abs(a[:, 2]).max()), 1),
    )
    for k, c in enumerate(q["crafts"]):
        d = dict(
            nama=c["name"], model=c["model"], bergerak=k in moving, jarak=round(float(room[k]), 1)
        )
        if k in moving and not kind:
            role, wrong = rule(r, k)
            d.update(aturan=role, pelanggaran=wrong if len(q["crafts"]) == 1 else None)
        out["kapal"].append(d)
    if lines:
        out["kali_waktu"] = round(out["waktu"] / q["nominal"], 2)
        out["dilewati"] = len(r.nav.skipped)
        out["galat_titik"] = round(
            max(
                [
                    float(np.hypot(a[:, 1] - x, a[:, 2] - y).min())
                    for x, y in q["route"]
                    if (x, y) not in r.nav.skipped
                ],
                default=0.0,
            ),
            2,
        )
    out["tabrakan"] = bool((room <= 0.05).any())
    out["aman"] = all(
        d["jarak"] >= (CLEAR if d["bergerak"] else CLEAR_STILL) for d in out["kapal"]
    )
    return out


def summary(rows):
    n = len(rows)
    hit = sum(q["tabrakan"] for q in rows)
    safe = sum(q["aman"] for q in rows)
    done = sum(q["selesai"] for q in rows)
    single = [q for q in rows if len(q["kapal"]) == 1]
    s = dict(
        kasus=n,
        tabrakan=hit,
        jarak_aman=safe,
        sampai_tujuan=done,
        persen_aman=round(100 * safe / n, 1),
        persen_tabrakan=round(100 * hit / n, 1),
        kasus_satu_kapal=len(single),
        aturan={},
    )
    if "kali_waktu" in rows[0]:
        end = [q for q in rows if q["selesai"]]
        s.update(
            kali_waktu_median=float(np.median([q["kali_waktu"] for q in end])),
            kali_waktu_maks=max(q["kali_waktu"] for q in end),
            galat_titik_maks=max(q["galat_titik"] for q in end),
            titik_dilewati=sum(q["dilewati"] for q in rows),
        )
        return s
    for role in sorted({q["kapal"][0]["aturan"] for q in single if "aturan" in q["kapal"][0]}):
        g = [q["kapal"][0] for q in single if q["kapal"][0].get("aturan") == role]
        s["aturan"][role] = dict(
            kasus=len(g),
            patuh=sum(q["pelanggaran"] is None for q in g),
            jarak_median=round(float(np.median([q["jarak"] for q in g])), 1),
            jarak_min=min(q["jarak"] for q in g),
        )
    return s


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--n", type=int, default=96)
    p.add_argument("--mulai", type=int, default=0)
    p.add_argument("--tanpa", action="store_true", help="avoidance switched off, for comparison")
    p.add_argument(
        "--survei",
        dest="jenis",
        action="store_const",
        const="survei",
        default="",
        help="whole surveys instead of single encounters",
    )
    p.add_argument(
        "--belok",
        dest="jenis",
        action="store_const",
        const="belok",
        help="the other vessel alters course on the way",
    )
    p.add_argument("--sensor", default=",".join([*vision.CAMERAS, "lidar"]))
    p.add_argument("--proses", type=int, default=12)
    p.add_argument("--nama", default="")
    o = p.parse_args()
    t0 = time.time()
    with ProcessPoolExecutor(o.proses) as ex:
        rows = list(
            ex.map(
                one,
                [
                    (s, not o.tanpa, tuple(o.sensor.split(",")), o.jenis)
                    for s in range(o.mulai, o.mulai + o.n)
                ],
                chunksize=2,
            )
        )
    s = summary(rows)
    print(json.dumps({k: v for k, v in s.items() if k != "aturan"}, ensure_ascii=False))
    for k, v in s["aturan"].items():
        print(f"  {k:14s} {v}")
    for q in rows:
        bad = [
            f"{d['nama']} {d['model']} {d['jarak']} m {d.get('aturan', 'diam')}" + (
                f" [{d['pelanggaran']}]" if d.get("pelanggaran") else ""
            )
            for d in q["kapal"]
        ]
        if not o.tanpa and (
            not q["aman"]
            or not q["selesai"]
            or q.get("kali_waktu", 0) > 1.8
            or q.get("galat_titik", 0) > 3.6
            or any(d.get("pelanggaran") for d in q["kapal"])
        ):
            if q["tabrakan"]:
                why = "TABRAKAN"
            elif not q["aman"]:
                why = "dekat"
            elif not q["selesai"]:
                why = "tidak selesai"
            else:
                why = "lama" if "kali_waktu" in q else "aturan"
            line = f"  kasus {q['seed']:4d} {q['laut']:12s} {why}: " + "; ".join(bad)
            if "kali_waktu" in q:
                line += f" | {q['kali_waktu']} kali waktu, titik {q['galat_titik']} m"
            print(line)
    if o.nama:
        (HERE / "hasil").mkdir(exist_ok=True)
        (HERE / "hasil" / f"{o.nama}.json").write_text(
            json.dumps(dict(ringkas=s, kasus=rows), indent=1, ensure_ascii=False)
        )
    print(f"{time.time() - t0:.0f} s")
