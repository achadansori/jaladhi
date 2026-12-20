#!/usr/bin/env python3
"""Random encounters without Gazebo: how often does Jaladhi pass clear, and does it keep the rules?

Every case is laid out so that the vessels would meet within a few metres if nobody acted, and the
other vessel never gives way. That is harder than real traffic, where the give-way vessel usually
does its part. Sea state, vessel, course, speed and things lying in the water are drawn at random.

    python3 evaluation/monte_carlo.py --n 200
    python3 evaluation/monte_carlo.py --n 200 --no-avoidance --name without

--survey   a whole survey of 3 to 5 lines instead of one straight line, with 2 to 4 vessels on the
           way: does it come back to every waypoint?
--turning  one other vessel passes within 25 m of Jaladhi and alters course by 15 to 75 degrees on
           the way
--sensors  only these sensors, for example front,lidar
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

import fast_sim  # noqa: E402
from jaladhi_control import colreg, vision  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
SPEEDS = {"fishing_boat": (0.8, 3.2), "jukung": (0.5, 2.2), "tug": (1.5, 3.4)}  # m/s
CRUISE, LEG = 1.5, 210.0
CLEAR, CLEAR_STILL = 5.0, 2.0  # wanted water between the hulls m


def case(seed):
    """Vessels that would meet Jaladhi on its line if nobody did anything."""
    g = np.random.default_rng(7919 * seed + 13)
    crafts = []
    for i in range(1 if g.random() < 0.7 else 2):
        model = str(g.choice(["fishing_boat", "fishing_boat", "jukung", "tug"]))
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
                name=f"vessel{i + 1}",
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
                ["red_buoy", "green_buoy", "mooring_buoy", "jukung", "fishing_boat"]
            )
        )
        crafts.append(
            dict(
                name=f"still{i + 1}", model=model, x=g.uniform(40, 170), y=g.uniform(-30, 30),
                yaw=g.uniform(-3, 3), speed=0.0,
            )
        )
    return dict(
        label=f"random {seed}",
        sea=str(g.choice(["flat", "strait_calm", "strait_waves", "java"])),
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
        model = str(g.choice(["fishing_boat", "fishing_boat", "jukung", "tug"]))
        v = g.uniform(*SPEEDS[model])
        course = g.uniform(-math.pi, math.pi)
        meet = g.uniform(45, far[-1] / CRUISE - 15)
        x, y = (np.interp(CRUISE * meet, far, p[:, k]) + g.uniform(-5, 5) for k in (0, 1))
        c, s = math.cos(course), math.sin(course)
        crafts.append(
            dict(
                name=f"vessel{i + 1}",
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
                ["red_buoy", "green_buoy", "mooring_buoy", "jukung", "fishing_boat"]
            )
        )
        crafts.append(
            dict(
                name=f"still{i + 1}",
                model=model,
                x=g.uniform(20, length - 5),
                y=side * g.uniform(-10, gap * (n - 1) + 10),
                yaw=g.uniform(-3, 3),
                speed=0.0,
            )
        )
    return dict(
        label=f"random survey {seed}",
        sea=str(g.choice(["flat", "strait_calm", "strait_waves", "java"])),
        start=(0, 0, 0.0),
        route=[(float(a), float(b)) for a, b in route],
        chart=[],
        crafts=crafts,
        nominal=float(far[-1] / CRUISE),
    )


def turning(seed):
    """One vessel that alters course on the way, sometimes only then towards Jaladhi."""
    g = np.random.default_rng(6101 * seed + 7)
    model = str(g.choice(["fishing_boat", "fishing_boat", "jukung", "tug"]))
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
        label=f"turning {seed}",
        sea=str(g.choice(["flat", "strait_calm", "strait_waves", "java"])),
        start=(0, 0, 0.0),
        route=[(LEG, 0)],
        chart=[],
        crafts=[
            dict(
                name="vessel1",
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
            return role, "passed starboard to starboard"
    elif role == colreg.GIVE_WAY:
        cross = np.nonzero(np.diff(np.sign(side)) != 0)[0]
        if any(0 < ahead[q] < 30 for q in cross):
            return role, "crossed ahead"
    elif role in (colreg.STAND_ON, colreg.OVERTAKEN):
        # time to the closest approach if both went straight on, at the moment of the first own
        # action
        q = np.nonzero(act[i:j])[0]
        if len(q):
            q = i + int(q[0])
            t, _ = colreg.approach(dx[q], dy[q], -v[0], -v[1])
            if t > 40:
                return role, f"acted {t:.0f} s before the closest point"
        # Rule 17c is about a vessel on the own port side; when it has crossed the bow, port is the
        # way round its stern
        port = colreg.wrap(np.arctan2(dy, dx) - a[:, 3]) > 0
        if role == colreg.STAND_ON and ((a[:, 5] > 0.01) & port)[i:j].any():
            return role, "turned left for a vessel on the left"
    # Rules 8d, 13a, 14a and 16: keep well clear
    if role in (colreg.HEAD_ON, colreg.GIVE_WAY, colreg.OVERTAKING) and room[j] < CLEAR:
        return role, "did not keep clear"
    return role, None


def one(job):
    seed, avoid, sensors, kind = (*job, "")[:4]
    lines = kind == "survey"
    q = {"": case, "survey": survey, "turning": turning}[kind](seed)
    r = fast_sim.Run(q, seed=seed, avoid=avoid, sensors=sensors).run(
        limit=2.5 * q["nominal"] + 150 if lines else 300.0
    )
    a = r.log
    room = a[:, 8:].min(0)
    moving = [k for k, c in enumerate(q["crafts"]) if c["speed"] > 0]
    out = dict(
        seed=seed,
        sea=q["sea"],
        time=round(float(a[-1, 0]), 1),
        finished=bool(r.nav.route.done),
        crafts=[],
        deviation=round(float(np.abs(a[:, 2]).max()), 1),
    )
    for k, c in enumerate(q["crafts"]):
        d = dict(
            name=c["name"],
            model=c["model"],
            moving=k in moving,
            clearance=round(float(room[k]), 1),
        )
        if k in moving and not kind:
            role, wrong = rule(r, k)
            d.update(rule=role, violation=wrong if len(q["crafts"]) == 1 else None)
        out["crafts"].append(d)
    if lines:
        out["time_ratio"] = round(out["time"] / q["nominal"], 2)
        out["skipped"] = len(r.nav.skipped)
        out["waypoint_error"] = round(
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
    out["collision"] = bool((room <= 0.05).any())
    out["safe"] = all(
        d["clearance"] >= (CLEAR if d["moving"] else CLEAR_STILL) for d in out["crafts"]
    )
    return out


def summary(rows):
    n = len(rows)
    hit = sum(q["collision"] for q in rows)
    safe = sum(q["safe"] for q in rows)
    done = sum(q["finished"] for q in rows)
    single = [q for q in rows if len(q["crafts"]) == 1]
    s = dict(
        cases=n,
        collisions=hit,
        safe=safe,
        finished=done,
        safe_percent=round(100 * safe / n, 1),
        collision_percent=round(100 * hit / n, 1),
        single_vessel_cases=len(single),
        rules={},
    )
    if "time_ratio" in rows[0]:
        end = [q for q in rows if q["finished"]]
        s.update(
            time_ratio_median=float(np.median([q["time_ratio"] for q in end])),
            time_ratio_max=max(q["time_ratio"] for q in end),
            waypoint_error_max=max(q["waypoint_error"] for q in end),
            waypoints_skipped=sum(q["skipped"] for q in rows),
        )
        return s
    for role in sorted({q["crafts"][0]["rule"] for q in single if "rule" in q["crafts"][0]}):
        g = [q["crafts"][0] for q in single if q["crafts"][0].get("rule") == role]
        s["rules"][role] = dict(
            cases=len(g),
            kept=sum(q["violation"] is None for q in g),
            clearance_median=round(float(np.median([q["clearance"] for q in g])), 1),
            clearance_min=min(q["clearance"] for q in g),
        )
    return s


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--n", type=int, default=96)
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--no-avoidance", action="store_true", help="for comparison")
    p.add_argument(
        "--survey",
        dest="kind",
        action="store_const",
        const="survey",
        default="",
        help="whole surveys instead of single encounters",
    )
    p.add_argument(
        "--turning",
        dest="kind",
        action="store_const",
        const="turning",
        help="the other vessel alters course on the way",
    )
    p.add_argument("--sensors", default=",".join([*vision.CAMERAS, "lidar"]))
    p.add_argument("--processes", type=int, default=12)
    p.add_argument("--name", default="")
    o = p.parse_args()
    t0 = time.time()
    with ProcessPoolExecutor(o.processes) as ex:
        rows = list(
            ex.map(
                one,
                [
                    (s, not o.no_avoidance, tuple(o.sensors.split(",")), o.kind)
                    for s in range(o.start, o.start + o.n)
                ],
                chunksize=2,
            )
        )
    s = summary(rows)
    print(json.dumps({k: v for k, v in s.items() if k != "rules"}, ensure_ascii=False))
    for k, v in s["rules"].items():
        print(f"  {k:14s} {v}")
    for q in rows:
        bad = [
            f"{d['name']} {d['model']} {d['clearance']} m {d.get('rule', 'still')}" + (
                f" [{d['violation']}]" if d.get("violation") else ""
            )
            for d in q["crafts"]
        ]
        if not o.no_avoidance and (
            not q["safe"]
            or not q["finished"]
            or q.get("time_ratio", 0) > 1.8
            or q.get("waypoint_error", 0) > 3.6
            or any(d.get("violation") for d in q["crafts"])
        ):
            if q["collision"]:
                why = "COLLISION"
            elif not q["safe"]:
                why = "close"
            elif not q["finished"]:
                why = "not finished"
            else:
                why = "slow" if "time_ratio" in q else "rule"
            line = f"  case {q['seed']:4d} {q['sea']:12s} {why}: " + "; ".join(bad)
            if "time_ratio" in q:
                line += f" | {q['time_ratio']} times the time, waypoint {q['waypoint_error']} m"
            print(line)
    if o.name:
        (HERE / "results").mkdir(exist_ok=True)
        (HERE / "results" / f"{o.name}.json").write_text(
            json.dumps(dict(summary=s, cases=rows), indent=1, ensure_ascii=False)
        )
    print(f"{time.time() - t0:.0f} s")
