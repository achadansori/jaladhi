#!/usr/bin/env python3
"""Pictures of the sea in Gazebo with YOLO labels for the three classes of the paper: boat, head
(the bow) and buoy.

Every world has its own sea state, light, clouds, water colour, paint and traffic; about 24 cameras
at the height of the mast look at it. The labels are not drawn by hand: every triangle of every
FreeCAD model is projected into the picture, parts under the waves or behind another vessel fall
away, and the box goes around what is left. Training, validation and test (70/20/10 as in the
paper) come from different worlds.

Takes a few minutes and needs a sourced workspace.
"""

import argparse
import concurrent.futures as cf
import functools
import json
import math
import os
import pathlib
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(_v, "1")  # the work is spread over processes, not over threads

import cv2  # noqa: E402
import numpy as np  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parent / "ros2_ws" / "src" / "jaladhi_gazebo"
sys.path.insert(0, str(PKG / "scripts"))
import buat_dunia  # noqa: E402

CLASSES = ["boat", "head", "buoy"]
W, H, FOV = 640, 360, math.radians(70.42)
F = W / 2 / math.tan(FOV / 2)
WORLDS = ["train"] * 14 + ["val"] * 4 + ["test"] * 2
CAMERAS, SHOTS = 18, (1.0, 6.0)  # cameras per world, moments of the pictures in s
# the first fifth of the hull: x from, half width (m), without outriggers
BOW = {"perahu": (3.64, 1.8), "jukung": (1.97, 0.5), "tunda": (6.70, 3.9)}
KIND = {
    "perahu": 0, "jukung": 0, "tunda": 0, "pelampung_merah": 2, "pelampung_hijau": 2,
    "pelampung_tambat": 2, "anjungan": None,
}
REACH = {
    "perahu": 130, "jukung": 75, "tunda": 230, "pelampung_merah": 110, "pelampung_hijau": 110,
    "pelampung_tambat": 45, "anjungan": 300,
}
SEAS = ["selat_tenang", "selat_ombak", "jawa", "jawa_kasar"]
PAINT = {
    "perahu": [
        (0.05, 0.50, 0.52), (0.93, 0.90, 0.78), (0.18, 0.45, 0.80), (0.96, 0.76, 0.06),
        (0.45, 0.10, 0.08),
    ],
    "jukung": [(0.92, 0.92, 0.90), (0.18, 0.45, 0.80), (0.78, 0.07, 0.07)],
    "tunda": [(0.07, 0.08, 0.10), (0.92, 0.92, 0.90), (0.93, 0.42, 0.05)],
}
COLOURS = [
    (0.05, 0.50, 0.52), (0.93, 0.90, 0.78), (0.18, 0.45, 0.80), (0.96, 0.76, 0.06),
    (0.78, 0.07, 0.07), (0.92, 0.92, 0.90), (0.06, 0.45, 0.20), (0.10, 0.14, 0.35),
    (0.80, 0.45, 0.10), (0.40, 0.42, 0.45), (0.25, 0.15, 0.10), (0.55, 0.75, 0.85),
]


def rotation(roll, pitch, yaw):
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


# One world

def painted(folder, model, rng):
    """Copy of a vessel in other colours; the boats of one harbour never look the same."""
    name = f"{model}_cat"
    src, dst = PKG / "models" / model / "meshes", folder / name / "meshes"
    dst.mkdir(parents=True, exist_ok=True)
    swap = {c: COLOURS[k] for c, k in zip(PAINT[model], rng.permutation(len(COLOURS)))}
    out = []
    for block in (src / f"{model}.mtl").read_text().split("newmtl ")[1:]:
        now = [float(q) for q in block.split("Kd ")[1].split()[:3]]
        for old, new in swap.items():
            if max(abs(a - b) for a, b in zip(now, old)) < 0.012:
                rgb = " ".join(
                    f"{q:.3f}" for q in np.clip(np.array(new) * rng.uniform(0.75, 1.1), 0, 1)
                )
                block = (
                    f"{block.split()[0]}\nKa {rgb}\nKd {rgb}\nKs 0.10 0.10 0.10\nNs 30\nd 1.00\n"
                )
        out.append("newmtl " + block)
    (dst / f"{model}.mtl").write_text("\n".join(out))
    if not (dst / f"{model}.obj").exists():
        os.symlink(src / f"{model}.obj", dst / f"{model}.obj")
    (folder / name / "model.config").write_text(f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
</model>
""")
    (folder / name / "model.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{name}">
    <static>true</static>
    <link name="body">
      <visual name="v">
        <geometry><mesh><uri>model://{name}/meshes/{model}.obj</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
""")
    return name


def traffic(rng):
    """Eight to ten vessels and buoys spread over the water, most of them under way."""
    names = (
        ["perahu"] * 3 + ["jukung"] * 2 + ["tunda"] * int(rng.random() < 0.75)
        + list(rng.choice(["pelampung_merah", "pelampung_hijau", "pelampung_tambat"], 3))
        + ["anjungan"] * int(rng.random() < 0.4)
    )
    out = []
    for i, m in enumerate(names):
        for _ in range(200):
            r, a = (
                (rng.uniform(0, 1) ** 0.6 * 110, rng.uniform(0, 2 * math.pi))
                if m != "anjungan"
                else (rng.uniform(140, 260), rng.uniform(0, 2 * math.pi))
            )
            x, y = r * math.cos(a), r * math.sin(a)
            need = {"tunda": 32, "anjungan": 60}.get(m, 17)
            if all(
                math.hypot(x - c["x"], y - c["y"]) > max(need, {"tunda": 32}.get(c["model"], 17))
                for c in out
            ):
                break
        yaw = rng.uniform(-math.pi, math.pi)
        c = dict(name=f"k{i}", model=m, x=x, y=y, yaw=yaw)
        if KIND[m] == 0 and rng.random() < 0.6:
            v = rng.uniform(1.0, 4.0)
            c.update(speed=v, route=[(x + 400 * math.cos(yaw), y + 400 * math.sin(yaw), v)])
        out.append(c)
    return out


def cameras(rng, crafts):
    """Camera poses: most look past one of the vessels, some only at the open sea."""
    out = []
    while len(out) < CAMERAS:
        c = crafts[rng.integers(len(crafts))]
        far = REACH[c["model"]]
        d = math.exp(rng.uniform(math.log(7 if c["model"] != "tunda" else 18), math.log(far)))
        a = rng.uniform(-math.pi, math.pi)
        x, y = c["x"] + d * math.cos(a), c["y"] + d * math.sin(a)
        if (
            min(math.hypot(x - q["x"], y - q["y"]) for q in crafts)
            < {"tunda": 16}.get(c["model"], 6.5)
        ):
            continue
        yaw = (
            math.atan2(c["y"] - y, c["x"] - x) + rng.uniform(-0.5, 0.5) * FOV
            + (math.pi * rng.uniform(0.5, 1.5) if rng.random() < 0.06 else 0)
        )
        out.append(
            (x, y, 0.99 + rng.normal(0, 0.12), rng.normal(0, 0.055), rng.normal(0, 0.05), yaw)
        )
    return out


@functools.lru_cache(maxsize=None)
def mesh(model):
    """Triangles of a vessel, long ones split so that the bow and the painting order from far to
    near come out right.
    """
    tri = np.load(PKG / "models" / model / "meshes" / "segitiga.npy").astype(float)
    most = {"tunda": 0.7, "anjungan": 3.0}.get(model, 0.4)
    done = []
    while len(tri):
        e = np.linalg.norm(tri - np.roll(tri, -1, 1), axis=2)  # edge k runs from corner k to k + 1
        big = e.max(1) > most
        done.append(tri[~big])
        t, k = tri[big], e[big].argmax(1)
        i = np.arange(len(t))
        a, b, c = t[i, k], t[i, (k + 1) % 3], t[i, (k + 2) % 3]
        m = (a + b) / 2
        tri = np.concatenate([np.stack([a, m, c], 1), np.stack([m, b, c], 1)])
    return np.concatenate(done)


def paint(uv, depth, value):
    """Number of the nearest triangle group in every pixel (0 = none). Triangles smaller than two
    pixels go in as single points, which is much faster.
    """
    small = (np.ptp(uv[:, :, 0], 1) < 2) & (np.ptp(uv[:, :, 1], 1) < 2)
    mask, far = np.zeros((H, W), np.int32), np.full((H, W), 1e9, np.float32)
    order = np.nonzero(~small)[0]
    order = order[np.argsort(-depth[order])]
    pts = np.clip(uv, -4000, 4000).round().astype(np.int32)
    for k in order:
        cv2.fillConvexPoly(mask, pts[k], int(value[k]))
        cv2.fillConvexPoly(far, pts[k], float(depth[k]))
    i = np.nonzero(small)[0]
    if len(i):
        i = i[np.argsort(-depth[i])]  # the nearest is written last and stays
        q = uv[i].mean(1).round().astype(int)
        ok = (q[:, 0] >= 0) & (q[:, 0] < W) & (q[:, 1] >= 0) & (q[:, 1] < H)
        x, y, i = q[ok, 0], q[ok, 1], i[ok]
        d, v = np.full((H, W), 1e9, np.float32), np.zeros((H, W), np.int32)
        d[y, x], v[y, x] = depth[i], value[i]
        near = d < far
        mask[near] = v[near]
    return mask


def water(x, y, waves, t, cell=0.2):
    """Height of the sea at many points, read from a grid of 0.2 m around them (the shortest wave
    is more than a metre long).
    """
    gx = np.arange(x.min(), x.max() + 2 * cell, cell)
    gy = np.arange(y.min(), y.max() + 2 * cell, cell)
    k = waves[:, 1] ** 2 / 9.81
    a = np.exp(1j * np.outer(gx, k * np.cos(waves[:, 2]))) * (
        waves[:, 0] * np.exp(1j * (waves[:, 3] - waves[:, 1] * t))
    )
    z = (a @ np.exp(1j * np.outer(k * np.sin(waves[:, 2]), gy))).real
    u, v = (x - gx[0]) / cell, (y - gy[0]) / cell
    i, j = u.astype(int), v.astype(int)
    u, v = u - i, v - j
    return (
        (z[i, j] * (1 - u) + z[i + 1, j] * u) * (1 - v)
        + (z[i, j + 1] * (1 - u) + z[i + 1, j + 1] * u) * v
    )


def above(tri, h):
    """Triangles cut at the water: only what has h > 0 (height over the local surface) stays.
    Returns the triangles and which one each came from.
    """
    up = h > 0
    n = up.sum(1)
    which = np.arange(len(tri))
    out, src = [tri[n == 3]], [which[n == 3]]
    for keep in (1, 2):
        t, q, b, w = tri[n == keep], h[n == keep], up[n == keep], which[n == keep]
        if len(t):
            first = np.argmax(b if keep == 1 else ~b, 1)
            i = np.arange(len(t))
            (a, ha), (p, hp), (r, hr) = (
                (t[i, (first + k) % 3], q[i, (first + k) % 3]) for k in range(3)
            )
            u, v = a + (ha / (ha - hp))[:, None] * (p - a), a + (ha / (ha - hr))[:, None] * (r - a)
            out += (
                [np.stack([a, u, v], 1)]
                if keep == 1
                else [np.stack([u, p, r], 1), np.stack([u, r, v], 1)]
            )
            src += [w] if keep == 1 else [w, w]
    return np.concatenate(out), np.concatenate(src)


def label(job):
    """Boxes of one picture from the geometry. Returns YOLO lines."""
    pose, crafts, waves, t = job
    r, p = rotation(*pose[3:]), np.array(pose[:3])
    faces, ids, parts = [], [], {}
    for n, (model, x, y, yaw, z, roll, pitch) in enumerate(crafts):
        d = math.hypot(x - p[0], y - p[1])
        if d > REACH[model] * 1.9 + 30:
            continue
        ahead = (np.array((x, y, z)) - p) @ r
        size = 40 if model == "anjungan" else 13  # radius of a circle around the vessel
        if (
            ahead[0] < -size
            or abs(ahead[1]) - size / math.cos(FOV / 2) > max(ahead[0], 0) * math.tan(FOV / 2)
        ):
            continue  # nothing of it can be in the picture
        tri = mesh(model)
        x_bow, half = BOW.get(model, (1e9, 0))
        centre = tri.mean(1)
        bow = (centre[:, 0] > x_bow) & (np.abs(centre[:, 1]) < half)
        q = tri @ rotation(roll, pitch, yaw).T + (x, y, z)
        h = q[:, :, 2] - water(q[:, :, 0], q[:, :, 1], waves, t)
        q, src = above(q, h)
        c, bow = (q - p) @ r, bow[src]  # camera axes: x forward, y left, z up
        ok = (c[:, :, 0] > 0.3).all(1)
        c, b = c[ok], bow[ok]
        if not len(c):
            continue
        uv = np.stack(
            [W / 2 - F * c[:, :, 1] / c[:, :, 0], H / 2 - F * c[:, :, 2] / c[:, :, 0]], 2
        )
        ok = (
            (uv[:, :, 0].max(1) > 0)
            & (uv[:, :, 0].min(1) < W)
            & (uv[:, :, 1].max(1) > 0)
            & (uv[:, :, 1].min(1) < H)
        )
        if not ok.any():
            continue
        uv, b, depth = uv[ok], b[ok], c[ok, :, 0].mean(1)
        faces.append((depth, uv))
        ids.append(np.where(b & (KIND[model] == 0), 2 * n + 2, 2 * n + 1))
        parts[n] = (KIND[model], uv, b)
    if not faces:
        return []
    depth = np.concatenate([f[0] for f in faces])
    uv = np.concatenate([f[1] for f in faces])
    i = np.concatenate(ids)
    mask = paint(uv, depth, i)
    out = []

    def box(where, kind, least):
        y, x = np.nonzero(where)
        if len(x) < 8:
            return
        x0, x1, y0, y1 = x.min(), x.max() + 1, y.min(), y.max() + 1
        if x1 - x0 >= least[0] and y1 - y0 >= least[1]:
            out.append(
                f"{kind} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} {(x1 - x0) / W:.6f} "
                f"{(y1 - y0) / H:.6f}"
            )

    for n, (kind, uv, b) in parts.items():
        if kind is None:
            continue
        own = paint(uv, np.ones(len(uv)), np.ones(len(uv)))
        whole = (mask == 2 * n + 1) | (mask == 2 * n + 2)
        if whole.sum() < 0.3 * own.sum():
            continue
        box(whole, kind, (6, 4))
        if kind == 0 and b.any():
            bow = paint(uv[b], np.ones(b.sum()), np.ones(b.sum()))
            seen = mask == 2 * n + 2
            if seen.sum() > 0.45 * bow.sum() and np.ptp(np.nonzero(bow)[0]) >= 4:
                box(seen, 1, (4, 4))
    return out


def camera_model(i, pose, noise):
    return f"""
    <model name="cam{i}">
      <static>true</static>
      <pose>{" ".join(f"{q:.5f}" for q in pose)}</pose>
      <link name="l">
        <sensor name="c" type="camera">
          <topic>/cam{i}</topic>
          <update_rate>1</update_rate>
          <always_on>true</always_on>
          <camera>
            <horizontal_fov>{FOV:.5f}</horizontal_fov>
            <image><width>{W}</width><height>{H}</height></image>
            <clip><near>0.1</near><far>4000</far></clip>
            <noise><type>gaussian</type><mean>0</mean><stddev>{noise:.4f}</stddev></noise>
          </camera>
        </sensor>
      </link>
    </model>"""


def world(job):
    """Runs one simulation and returns the pictures with everything needed for the labels."""
    index, split, seed = job
    rng = np.random.default_rng(seed)
    folder = pathlib.Path(tempfile.mkdtemp(prefix="jaladhi_set_"))
    try:
        crafts = traffic(rng)
        looks = {m: painted(folder, m, rng) for m in PAINT}
        poses = cameras(rng, crafts)
        extra = "".join(
            camera_model(i, p, rng.uniform(0.002, 0.012)) for i, p in enumerate(poses)
        )
        deep = (
            np.array(
                [
                    (0.012, 0.075, 0.085), (0.010, 0.050, 0.090), (0.030, 0.095, 0.080),
                    (0.055, 0.085, 0.060), (0.008, 0.030, 0.055),
                ][rng.integers(5)]
            )
            * rng.uniform(0.7, 1.3)
        )
        sky = dict(
            azimuth=rng.uniform(0, 360), elevation=rng.uniform(10, 78),
            cloud=rng.uniform(0.15, 0.95), haze=rng.uniform(0, 0.9), deep=tuple(deep),
            seed=rng.uniform(0, 1),
        )
        sea = SEAS[index % 4]
        path = buat_dunia.build(
            folder, sea, crafts, sky=sky, seed=int(rng.integers(1e6)), vessel=False, extra=extra,
            realtime=0, step=0.01,
        )
        text = path.read_text()
        for m, new in looks.items():
            text = text.replace(f"<uri>model://{m}</uri>", f"<uri>model://{new}</uri>")
        path.write_text(text)
        part = f"set{os.getpid()}_{index}"
        env = dict(
            os.environ, GZ_PARTITION=part, GZ_SIM_RESOURCE_PATH=f"{folder}:{PKG / 'models'}"
        )
        os.environ["GZ_PARTITION"] = part
        from gz.msgs10.float_v_pb2 import Float_V
        from gz.msgs10.image_pb2 import Image
        from gz.transport13 import Node
        shots, truth, lock = {}, [], threading.Lock()

        def image(m, i):
            t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
            for k, want in enumerate(SHOTS):
                if abs(t - want) < 0.2 and (i, k) not in shots:
                    with lock:
                        shots[i, k] = (
                            t,
                            np.frombuffer(m.data, np.uint8).reshape(
                                m.height, m.width, 3
                            )[:, :, ::-1].copy(),
                        )

        node = Node()
        for i in range(len(poses)):
            node.subscribe(Image, f"/cam{i}", lambda m, i=i: image(m, i))
        node.subscribe(Float_V, "/jaladhi/lalu_lintas", lambda m: truth.append(list(m.data)))
        run = subprocess.Popen(
            ["gz", "sim", "-r", "-s", "--headless-rendering", str(path)],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        end = time.time() + 60
        while time.time() < end and len(shots) < len(poses) * len(SHOTS) and run.poll() is None:
            time.sleep(0.1)
        if run.poll() is None:
            os.killpg(run.pid, signal.SIGINT)
            try:
                run.wait(6)
            except subprocess.TimeoutExpired:
                os.killpg(run.pid, signal.SIGKILL)
        waves = np.array(
            [
                [float(q) for q in line.split(",")[1:]]
                for line in open(folder / "laut.csv")
                if line.startswith("wave")
            ]
        )
        a = np.array([q for q in truth if len(q) == 1 + 9 * len(crafts)])
        out = []
        for (i, k), (t, im) in sorted(shots.items()):
            row = a[np.argmin(np.abs(a[:, 0] - t)), 1:].reshape(-1, 9)
            state = [(c["model"], q[0], q[1], q[2], q[6], q[7], q[8]) for c, q in zip(crafts, row)]
            out.append((f"{split}_{index:02d}_{i:02d}_{k}", im, (poses[i], state, waves, t)))
        return split, out
    finally:
        shutil.rmtree(folder, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default=str(HERE / "dataset"))
    ap.add_argument("--worlds", type=int, default=len(WORLDS))
    ap.add_argument("--seed", type=int, default=2026)
    a = ap.parse_args()
    out = pathlib.Path(a.out)
    for d in ("images", "labels"):
        shutil.rmtree(out / d, ignore_errors=True)
    count, boxes = {}, {c: 0 for c in CLASSES}
    t0 = time.time()
    with (
        cf.ProcessPoolExecutor(2, max_tasks_per_child=1) as sims, cf.ProcessPoolExecutor(8) as pool
    ):
        for split, shots in sims.map(
            world, [(i, s, a.seed + i) for i, s in enumerate(WORLDS[:a.worlds])]
        ):
            for d in ("images", "labels"):
                (out / d / split).mkdir(parents=True, exist_ok=True)
            for (name, im, _), lines in zip(shots, pool.map(label, [q[2] for q in shots])):
                cv2.imwrite(
                    str(out / "images" / split / f"{name}.jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 93]
                )
                (
                    out / "labels" / split / f"{name}.txt"
                ).write_text("".join(line + "\n" for line in lines))
                count[split] = count.get(split, 0) + 1
                for line in lines:
                    boxes[CLASSES[int(line[0])]] += 1
            print(f"{time.time() - t0:5.0f} s  {split}: {len(shots)} pictures", flush=True)
    (out / "data.yaml").write_text(
        "path: .\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n" + "".join(
            f"  {i}: {c}\n" for i, c in enumerate(CLASSES)
        )
    )
    print(json.dumps(dict(pictures=count, boxes=boxes)))


if __name__ == "__main__":
    main()
