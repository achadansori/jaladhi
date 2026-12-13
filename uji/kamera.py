#!/usr/bin/env python3
"""How many cameras does Jaladhi need? The same random encounters with 1 (as in the paper), 3, 4
and 5 cameras on the mast.

    python3 uji/kamera.py --n 96 --mulai 4000

Writes hasil/kamera.json.
"""

import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import monte_carlo as mc

import cepat
from jaladhi_control import vision

RINGS = {1: (0,), 3: (0, 65, -65), 4: (0, 65, -65, 180), 5: (0, 72, -72, 144, -144)}


def arrange(angles):
    names = {
        f"k{a}": (
            (0.150 + 0.125 * math.cos(math.radians(a)), 0.125 * math.sin(math.radians(a)), 0.992),
            math.radians(a),
        )
        for a in angles
    }
    vision.CAMERAS.clear()
    vision.CAMERAS.update(names)
    cepat.Run.CAMERA = {n: 0.2 if n == "k0" else 0.4 for n in names}
    return (*names, "lidar")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--n", type=int, default=72)
    p.add_argument("--mulai", type=int, default=0)
    p.add_argument("--kamera", default="1,3,4,5")
    p.add_argument("--proses", type=int, default=12)
    o = p.parse_args()
    f = mc.HERE / "hasil" / "kamera.json"
    f.parent.mkdir(exist_ok=True)
    out = json.loads(f.read_text()) if f.exists() else {}
    for n in map(int, o.kamera.split(",")):
        t0 = time.time()
        sensors = arrange(RINGS[n])
        # forked now, so the workers know this arrangement
        with ProcessPoolExecutor(o.proses) as ex:
            rows = list(
                ex.map(
                    mc.one,
                    [(s, True, sensors) for s in range(o.mulai, o.mulai + o.n)],
                    chunksize=2,
                )
            )
        out[str(n)] = mc.summary(rows)
        out[str(n)]["terdekat"] = sorted(
            min(d["jarak"] for d in q["kapal"] if d["bergerak"]) for q in rows
        )[:10]
        f.write_text(json.dumps(out, indent=1, ensure_ascii=False))
        print(
            n,
            "kamera:",
            {k: v for k, v in out[str(n)].items() if k != "aturan"},
            f"{time.time() - t0:.0f} s",
            flush=True,
        )
