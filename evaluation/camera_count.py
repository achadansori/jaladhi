#!/usr/bin/env python3
"""How many cameras does Jaladhi need? The same random encounters with 1 (as in the paper), 3, 4
and 5 cameras on the mast.

    python3 evaluation/camera_count.py --n 96 --start 4000

Writes results/camera_count.json.
"""

import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import monte_carlo as mc

import fast_sim
from jaladhi_control import vision

RINGS = {1: (0,), 3: (0, 65, -65), 4: (0, 65, -65, 180), 5: (0, 72, -72, 144, -144)}


def arrange(angles):
    names = {
        f"c{a}": (
            (0.150 + 0.125 * math.cos(math.radians(a)), 0.125 * math.sin(math.radians(a)), 0.992),
            math.radians(a),
        )
        for a in angles
    }
    vision.CAMERAS.clear()
    vision.CAMERAS.update(names)
    fast_sim.Run.CAMERA = {n: 0.2 if n == "c0" else 0.4 for n in names}
    return (*names, "lidar")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--n", type=int, default=72)
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--cameras", default="1,3,4,5")
    p.add_argument("--processes", type=int, default=12)
    o = p.parse_args()
    f = mc.HERE / "results" / "camera_count.json"
    f.parent.mkdir(exist_ok=True)
    out = json.loads(f.read_text()) if f.exists() else {}
    for n in map(int, o.cameras.split(",")):
        t0 = time.time()
        sensors = arrange(RINGS[n])
        # forked now, so the workers know this arrangement
        with ProcessPoolExecutor(o.processes) as ex:
            rows = list(
                ex.map(
                    mc.one,
                    [(s, True, sensors) for s in range(o.start, o.start + o.n)],
                    chunksize=2,
                )
            )
        out[str(n)] = mc.summary(rows)
        out[str(n)]["closest"] = sorted(
            min(d["clearance"] for d in q["crafts"] if d["moving"]) for q in rows
        )[:10]
        f.write_text(json.dumps(out, indent=1, ensure_ascii=False))
        print(
            n,
            "camera:" if n == 1 else "cameras:",
            {k: v for k, v in out[str(n)].items() if k != "rules"},
            f"{time.time() - t0:.0f} s",
            flush=True,
        )
