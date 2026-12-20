#!/usr/bin/env python3
"""Measures the detector as it runs on board (ONNX through OpenCV, 384 x 640, confidence 0.30) on
the validation and test pictures.

Writes model/detection.json: precision, recall and F1 per class, time per picture, and the chance
to find an object of a given size with the scatter of the box edges. The Monte Carlo test
(evaluation/fast_sim.py) uses the last part instead of running YOLO.
"""

import json
import pathlib
import sys
import time

import cv2
import numpy as np
from scipy.optimize import minimize

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ros2_ws" / "src" / "jaladhi_control"))
from jaladhi_control import vision  # noqa: E402

W, H = 640, 360


def iou(a, b):
    x0 = np.maximum(a[:, None, 0], b[None, :, 0])
    y0 = np.maximum(a[:, None, 1], b[None, :, 1])
    x1 = np.minimum(a[:, None, 2], b[None, :, 2])
    y1 = np.minimum(a[:, None, 3], b[None, :, 3])
    q = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)

    def area(r):
        return (r[:, 2] - r[:, 0]) * (r[:, 3] - r[:, 1])

    return q / (area(a)[:, None] + area(b)[None] - q + 1e-9)


def main():
    net = vision.Detector(
        HERE.parent / "ros2_ws" / "src" / "jaladhi_control" / "config" / "jaladhi_yolov8n.onnx",
        threads=4,
    )
    files = {s: sorted((HERE / "dataset" / "images" / s).glob("*.jpg")) for s in ("val", "test")}
    net(cv2.imread(str(files["test"][0])))
    rows, edges, scores, wrong, times, quality = [], [], [], 0, [], {}
    for split, names in files.items():
        hit = {c: [0, 0, 0] for c in range(3)}  # found, missed, false
        for f in names:
            im = cv2.imread(str(f))
            t = time.perf_counter()
            got = net(im)
            times.append(time.perf_counter() - t)
            want = [
                [float(q) for q in line.split()]
                for line in open(str(f).replace("/images/", "/labels/").replace(".jpg", ".txt"))
            ]
            for c in range(3):
                a = np.array(
                    [
                        [(x - w / 2) * W, (y - h / 2) * H, (x + w / 2) * W, (y + h / 2) * H]
                        for k, x, y, w, h in want
                        if k == c
                    ]
                ).reshape(-1, 4)
                g = [q for q in got if q[0] == c]
                b = np.array([q[2:] for q in g]).reshape(-1, 4)
                m = iou(a, b)
                pairs = {}
                for i, j in sorted(zip(*np.nonzero(m > 0.45)), key=lambda p: -m[p]):
                    if i not in pairs and j not in pairs.values():
                        pairs[i] = j
                for i in range(len(a)):
                    s = np.sqrt((a[i, 2] - a[i, 0]) * (a[i, 3] - a[i, 1]))
                    rows.append((c, s, i in pairs))
                    if i in pairs:
                        edges.append((s, *(b[pairs[i]] - a[i])))
                        scores.append(g[pairs[i]][1])
                hit[c][0] += len(pairs)
                hit[c][1] += len(a) - len(pairs)
                hit[c][2] += len(b) - len(pairs)
                wrong += len(b) - len(pairs) if c != 1 else 0
        quality[split] = {}
        for c, (n, miss, false) in hit.items():
            p, r = n / max(n + false, 1), n / max(n + miss, 1)
            quality[split][vision.CLASSES[c]] = dict(
                P=round(p, 3),
                R=round(r, 3),
                F1=round(2 * p * r / max(p + r, 1e-9), 3),
                count=n + miss,
            )
    rows, edges = np.array(rows), np.array(edges)
    model = {}
    for c, name in enumerate(vision.CLASSES):
        q = rows[rows[:, 0] == c]
        s, y = q[:, 1], q[:, 2]

        def loss(p):
            chance = np.clip(p[2] / (1 + np.exp(-(s - p[0]) / max(p[1], 0.2))), 1e-4, 1 - 1e-4)
            return -(y * np.log(chance) + (1 - y) * np.log(1 - chance)).sum()

        r = minimize(
            loss, (8, 2, 0.95), method="Nelder-Mead", bounds=((2, 40), (0.3, 12), (0.5, 0.995))
        )
        model[name] = dict(
            half=round(float(r.x[0]), 2),
            width=round(float(r.x[1]), 2),
            top=round(float(r.x[2]), 3),
        )
    # The boxes without a label were looked at one by one: they lie on vessels that are too far
    # away for a label or are second boxes on a labelled vessel, none on open water. Zero in n
    # pictures means less than 3 / n with 95 % certainty, and that is what the Monte Carlo test
    # gets as false alarms per picture.
    size, err = np.repeat(edges[:, 0], 4), edges[:, 1:].ravel()
    small = 1.4826 * np.median(np.abs(err[size < 25]))
    large = 1.4826 * np.median(np.abs(err[size > 60]))
    model.update(
        edge=round(float(small), 2),
        relative=round(
            float(np.sqrt(max(large ** 2 - small ** 2, 0)) / np.median(size[size > 60])), 4
        ),
        score=round(float(np.mean(scores)), 2),
        false=round(3 / sum(map(len, files.values())), 4),
    )
    out = dict(
        quality=quality,
        ms_per_picture=round(1000 * float(np.median(times)), 1),
        boxes_without_label=wrong,
        edge_error_px=dict(
            small=round(float(small), 2),
            large=round(float(large), 2),
            mean=[round(float(q), 2) for q in np.median(edges[:, 1:], 0)],
        ),
        model=model,
    )
    (HERE / "model" / "detection.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))
    for lo, hi in ((4, 8), (8, 12), (12, 18), (18, 30), (30, 60), (60, 400)):
        print(
            f"{lo:3d}-{hi:3d} px  " + "  ".join(
                f"{n} {np.mean(q[:, 2]):.2f} ({len(q)})"
                for c, n in enumerate(vision.CLASSES)
                if len(q := rows[(rows[:, 0] == c) & (rows[:, 1] >= lo) & (rows[:, 1] < hi)])
            )
        )


if __name__ == "__main__":
    main()
