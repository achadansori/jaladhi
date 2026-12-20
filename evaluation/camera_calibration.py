#!/usr/bin/env python3
"""Calibration of the detector on the simulated cameras: where YOLO puts the edges of its boxes,
how often it finds a craft of a given size and what it sees that is not there.

Vessels and buoys lie at known places 10 to 170 m around Jaladhi. The box that the hull must have
in the picture follows from the CAD outline, the true attitude and the lens, and is compared with
the box of YOLO. The distance that follows from the corrected box is compared with the nearest
point of the hull. It also counts how often the bow is found, by the angle from which a boat is
seen. On the real vessel the same can be done with a boat that carries an RTK receiver.

    python3 evaluation/camera_calibration.py --worlds 12

Writes results/camera_calibration.json. The constants LOWER, CUT_LOWER and OWN_PARTS in
jaladhi_control/vision.py and BEHIND in fast_sim.py were read off from its output by hand. Needs a
sourced workspace.
"""

import argparse
import json
import math
import multiprocessing as mp
import os
import pathlib
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
PKG = HERE.parent / "ros2_ws" / "src" / "jaladhi_gazebo"
PLUGINS = HERE.parent / "ros2_ws" / "install" / "jaladhi_gazebo" / "lib" / "jaladhi_gazebo"
MODELS = (
    ["fishing_boat"] * 5 + ["jukung"] * 3 + ["tug"] * 2
    + ["red_buoy", "green_buoy", "mooring_buoy"]
)


def scene(seed):
    """Fourteen craft all around, not in front of one another."""
    rng = np.random.default_rng(1000 + seed)
    n, turn, out = 14, rng.uniform(0, 2 * math.pi), []
    for i in range(n):
        a, model = turn + 2 * math.pi * (i + rng.uniform(-0.25, 0.25)) / n, str(rng.choice(MODELS))
        r = float(np.exp(rng.uniform(math.log(12 if model != "tug" else 25), math.log(170))))
        out.append(
            dict(
                name=f"c{i}",
                model=model,
                x=r * math.cos(a),
                y=r * math.sin(a),
                yaw=float(rng.uniform(-math.pi, math.pi)),
                speed=0.0,
            )
        )
    return out, ("strait_calm", "strait_waves", "java")[seed % 3]


def record(job):
    """One world for some seconds: pictures with the true positions."""
    seed, seconds = job
    os.environ["GZ_PARTITION"] = f"calibration{seed}"
    from gz.msgs10.float_v_pb2 import Float_V
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    import make_world
    from jaladhi_control.vision import CAMERAS
    crafts, sea = scene(seed)
    folder = pathlib.Path(tempfile.mkdtemp(prefix="jaladhi"))
    world = make_world.build(folder, sea, crafts, seed=seed)
    env = dict(
        os.environ,
        GZ_SIM_RESOURCE_PATH=str(PKG / "models"),
        GZ_SIM_SYSTEM_PLUGIN_PATH=str(PLUGINS),
    )
    cap = (
        [
            "systemd-run", "--user", "--scope", "-q", "-p", "MemoryMax=3G", "-p",
            "MemorySwapMax=256M", "--",
        ]
        if shutil.which("systemd-run")
        else []
    )
    p = subprocess.Popen(
        [*cap, "gz", "sim", "-r", "-s", "--headless-rendering", "-v", "1", str(world)],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    node, pictures, truth, traffic = Node(), [], [], []
    for c in CAMERAS:
        node.subscribe(
            Image,
            f"/jaladhi/camera_{c}",
            lambda m, c=c: pictures.append(
                (
                    m.header.stamp.sec + m.header.stamp.nsec * 1e-9,
                    c,
                    np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3).copy(),
                )
            ),
        )
    node.subscribe(Float_V, "/jaladhi/truth", lambda m: truth.append(list(m.data)))
    node.subscribe(Float_V, "/jaladhi/traffic", lambda m: traffic.append(list(m.data)))
    t0 = time.time()
    while time.time() - t0 < 45 and (not truth or truth[-1][0] < seconds) and p.poll() is None:
        time.sleep(0.05)
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(8)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    shutil.rmtree(folder, ignore_errors=True)
    return (
        seed,
        crafts,
        pictures,
        np.array(truth),
        np.array([q for q in traffic if len(q) == 1 + 9 * len(crafts)]),
    )


def overlap(a, b):
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    return w * h / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - w * h)


def compare(result, net, shot=None):
    """Rows: class, width and height of the true box, found, error of the four edges, cut at the
    picture edge, distance, lower edge; the boxes with nothing behind them; number of pictures;
    distances and directions after cleaning; and for whole boats the model, the angle off the bow
    from which they are seen and whether the bow was found.
    """
    import fast_sim
    import cv2
    from jaladhi_control import vision
    look, rows, extra, total, aim, bows = fast_sim.Yolo(), [], [], 0, [], []
    seed, crafts, pictures, tr, tf = result
    t0 = tf[:, 0]
    for t, name, im in pictures:
        if t < 0.6:
            continue
        total += 1
        s = [
            float(np.interp(t, tr[:, 0], np.unwrap(tr[:, k]) if k == 6 else tr[:, k]))
            for k in range(1, 7)
        ]
        axes, eye = vision.camera_axes(name, s[3:]), vision.camera_place(name, s[3:], s[:3])
        true, stems = [], []
        for k, c in enumerate(crafts):
            x, y, yaw, z = (
                float(
                    np.interp(
                        t, t0, np.unwrap(tf[:, 1 + 9 * k + j]) if j == 2 else tf[:, 1 + 9 * k + j]
                    )
                )
                for j in (0, 1, 2, 6)
            )
            hull, bow, _, _ = fast_sim.outline(c["model"])
            r = math.hypot(x - eye[0], y - eye[1])
            b = look._box(hull, (x, y, z), yaw, eye, axes)
            if b:
                # nearest point of the hull along the line of sight
                ring = fast_sim.placed(fast_sim.outline(c["model"])[2], x, y, yaw) - eye[:2]
                near = float((ring @ np.array([x - eye[0], y - eye[1]]) / r).min())
                true.append([r, fast_sim.CLASS[c["model"]], b, near, eye[2] - z])
                h = look._box(bow, (x, y, z), yaw, eye, axes) if bow else None
                angle = abs(
                    math.degrees(
                        (math.atan2(eye[1] - y, eye[0] - x) - yaw + math.pi) % (2 * math.pi)
                        - math.pi
                    )
                )
                if h and angle < 105:
                    true.append([r, 1, h])
                if h and b[2] - b[0] > 14 and b[0] > 2 and b[2] < vision.W - 2:
                    stems.append((c["model"], angle, h))
        found = net(cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
        bows += [
            (model, angle, any(f[0] == 1 and overlap(h, f[2:6]) > 0.2 for f in found))
            for model, angle, h in stems
        ]
        # after cleaning: distance to the nearest edge of the craft and direction, as the tracker
        # gets them
        for f in vision.objects(
            vision.clean(found, name), name, s[3:], gray=cv2.cvtColor(im, cv2.COLOR_RGB2GRAY)
        )[0]:
            if f["kind"] == "head":
                continue
            near, c = [], 0 if f["kind"] == "boat" else 2
            for q in true:
                if q[1] == c and overlap(q[2], f["box"]) > 0.35:
                    near.append((-overlap(q[2], f["box"]), q))
            if near:
                q = min(near, key=lambda u: u[0])[1]
                axis = vision.camera_axes(name, s[3:])
                forward = math.atan2(axis[1, 0], axis[0, 0])
                az, _ = vision.direction((q[2][0] + q[2][2]) / 2, q[2][3], axis[2], forward)
                if q[2][3] < vision.H - 2 and q[2][0] > 2 and q[2][2] < vision.W - 2:
                    aim.append(
                        [
                            c,
                            q[3],
                            q[4] / math.tan(max(f["depression"], 1e-3)),
                            math.degrees(vision.wrap(f["azimuth"] - az)),
                        ]
                    )
            elif not any(overlap(q[2], f["box"]) > 0.02 for q in true):
                aim.append([c, -1, eye[2] / math.tan(max(f["depression"], 1e-3)), 0])
        used = set()
        for r, c, b, *_ in sorted(true, key=lambda q: q[0]):
            hidden = max(
                [
                    max(0, min(b[2], q[2][2]) - max(b[0], q[2][0])) / (b[2] - b[0])
                    for q in true
                    if q[1] != 1 and q[0] < r - 1
                ]
                or [0]
            )
            best = max(
                (
                    (overlap(b, f[2:6]), i)
                    for i, f in enumerate(found)
                    if f[0] == c and i not in used
                ),
                default=(0, -1),
            )
            hit = best[0] > (0.35 if c != 1 else 0.2)
            if hit:
                used.add(best[1])
            if hidden > 0.3:
                continue
            e = [found[best[1]][2 + i] - b[i] for i in range(4)] if hit else [math.nan] * 4
            rows.append(
                [c, b[2] - b[0], b[3] - b[1], hit, *e, b[0] < 2 or b[2] > vision.W - 2, r, b[3]]
            )
        for i, f in enumerate(found):
            if i not in used and not any(overlap(q[2], f[2:6]) > 0.05 for q in true):
                extra.append(
                    [
                        name,
                        f[0],
                        round(f[1], 2),
                        *[round(float(q), 1) for q in f[2:6]],
                        seed,
                        round(t, 2),
                    ]
                )
                if shot:
                    cv2.imwrite(
                        f"{shot}_{len(extra)}_{name}.png", cv2.cvtColor(im, cv2.COLOR_RGB2BGR)
                    )
    return rows, extra, total, aim, bows


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--worlds", type=int, default=12)
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--recording", default="", help="file to keep the pictures in")
    o = p.parse_args()
    import fast_sim
    from jaladhi_control import vision
    from scipy.optimize import minimize
    net = vision.Detector(
        str(fast_sim.SRC / "jaladhi_control" / "config" / "jaladhi_yolov8n.onnx"), threads=6
    )
    rows, extra, pictures, aim, bows = [], [], 0, [], []
    pool = mp.get_context("spawn").Pool(2, maxtasksperchild=1)
    try:
        for q in pool.imap_unordered(
            record, [(s, o.seconds) for s in range(o.start, o.start + o.worlds)]
        ):
            if not len(q[4]):
                print(f"world {q[0]} gave no data, skipped")
                continue
            a, b, n, d, e = compare(q, net)
            rows, extra, pictures, aim, bows = rows + a, extra + b, pictures + n, aim + d, bows + e
    finally:
        # let running worlds end by themselves, a killed worker would leave its simulator behind
        pool.close()
        pool.join()
    r = np.array(rows, float)
    out = dict(
        pictures=pictures, objects=len(r), boxes_without_object=extra, edges_px={}, model={}
    )
    print(f"{pictures} pictures, {len(r)} objects in view, {len(extra)} boxes without object")
    for c, name in enumerate(vision.CLASSES):
        q = r[(r[:, 0] == c) & (r[:, 8] == 0)]
        size = np.sqrt(q[:, 1] * q[:, 2])
        out["edges_px"][name] = []
        for lo, hi in ((0, 8), (8, 12), (12, 18), (18, 30), (30, 60), (60, 999)):
            k = (size >= lo) & (size < hi)
            if k.sum() >= 8:
                e = q[k & (q[:, 3] == 1)][:, 4:8]
                d = dict(
                    size=[lo, hi],
                    count=int(k.sum()),
                    found=round(float(q[k, 3].mean()), 3),
                    median=np.round(np.median(e, 0), 2).tolist() if len(e) else None,
                    spread=(
                        np.round(1.4826 * np.median(np.abs(e - np.median(e, 0)), 0), 2).tolist()
                        if len(e)
                        else None
                    ),
                )
                out["edges_px"][name].append(d)
                print(
                    f"  {name:5s} {lo:3d}-{hi:3d} px: {d['count']:4d} objects, found "
                    f"{d['found']:.2f}, edges left/top/right/bottom {d['median']} spread "
                    f"{d['spread']}"
                )

        def cost(u):
            return -np.sum(
                np.log(
                    np.where(
                        q[:, 3] == 1,
                        g := np.clip(
                            np.clip(u[2], 0.3, 0.999) / (
                                1 + np.exp(-(size - u[0]) / max(u[1], 0.3))
                            ),
                            1e-6,
                            1 - 1e-6,
                        ),
                        1 - g,
                    )
                )
            )

        u = minimize(cost, (10, 2.5, 0.95), method="Nelder-Mead").x
        out["model"][name] = dict(
            half=round(float(u[0]), 2),
            width=round(float(max(u[1], 0.3)), 2),
            top=round(float(np.clip(u[2], 0.3, 0.999)), 3),
        )
    print(out["model"])
    # hulls that go on outside the picture: how far the lower edge is still under the water line
    # after the correction for whole boxes
    out["cut_off"] = []
    q = r[(r[:, 0] == 0) & (r[:, 8] == 1) & (r[:, 3] == 1) & (r[:, 10] < vision.H - 2)]
    left = q[:, 7] - np.interp(np.sqrt(q[:, 1] * q[:, 2]), *vision.LOWER[0])
    for lo, hi in ((10, 25), (25, 45), (45, 90), (90, 640)):
        e = left[(q[:, 1] >= lo) & (q[:, 1] < hi)]
        if len(e) >= 8:
            d = dict(
                width_px=[lo, hi],
                count=len(e),
                median=round(float(np.median(e)), 2),
                spread=round(float(1.4826 * np.median(np.abs(e - np.median(e)))), 2),
                range_90=np.round(np.percentile(e, (5, 95)), 1).tolist(),
            )
            out["cut_off"].append(d)
            print(
                f"  boats cut off by the border, {lo:3d}-{hi:3d} px in view: {len(e):4d} boxes, "
                f"water line {d['median']:+.1f} px, spread {d['spread']}, 90 % between "
                f"{d['range_90']}"
            )
    out["bow"] = {}
    for m in sorted({q[0] for q in bows}):
        out["bow"][m] = []
        for lo, hi in ((0, 30), (30, 60), (60, 90), (90, 105), (105, 120), (120, 150), (150, 181)):
            q = [w for model, angle, w in bows if model == m and lo <= angle < hi]
            if len(q) >= 8:
                out["bow"][m].append(
                    dict(
                        seen_from_deg=[lo, min(hi, 180)],
                        count=len(q),
                        found=round(float(np.mean(q)), 2),
                    )
                )
        print(
            f"  bow of the {m} found when seen from:",
            ", ".join(
                f"{d['seen_from_deg'][0]}-{d['seen_from_deg'][1]}° {d['found']:.2f}"
                for d in out["bow"][m]
            ),
        )
    a, out["distance"] = np.array(aim, float), []
    good = a[a[:, 1] > 0]
    out["false_objects"] = dict(
        count=int((a[:, 1] < 0).sum()), per_picture=round(float((a[:, 1] < 0).sum() / pictures), 4)
    )
    print(
        "false objects after cleaning:",
        out["false_objects"],
        [round(float(q)) for q in a[a[:, 1] < 0][:12, 2]],
    )
    for lo, hi in ((8, 15), (15, 25), (25, 40), (40, 60), (60, 90), (90, 130), (130, 200)):
        q = good[(good[:, 1] >= lo) & (good[:, 1] < hi)]
        if len(q) > 8:
            e = 100 * (q[:, 2] / q[:, 1] - 1)
            d = dict(
                distance_m=[lo, hi],
                count=len(q),
                error_median_percent=round(float(np.median(e)), 1),
                spread_percent=round(float(1.4826 * np.median(np.abs(e - np.median(e)))), 1),
                bearing_median_deg=round(float(np.median(q[:, 3])), 2),
                bearing_spread_deg=round(
                    float(1.4826 * np.median(np.abs(q[:, 3] - np.median(q[:, 3])))), 2
                ),
            )
            out["distance"].append(d)
            print(
                f"  {lo:3d}-{hi:3d} m: {len(q):4d} boxes, median distance error "
                f"{d['error_median_percent']:5.1f} %, spread {d['spread_percent']:4.1f} %, "
                f"bearing {d['bearing_median_deg']:5.2f}° spread {d['bearing_spread_deg']:.2f}°"
            )
    for q in extra[:20]:
        print("  without object:", q)
    (HERE / "results").mkdir(exist_ok=True)
    (HERE / "results" / "camera_calibration.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
