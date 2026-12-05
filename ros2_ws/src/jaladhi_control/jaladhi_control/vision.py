"""YOLOv8n on the camera pictures and what follows from them: direction and distance of boats and
buoys.

Distance comes from geometry, not from the size of the object: the camera stands h above the sea,
so an object whose water line lies an angle d below the horizon is h / tan(d) away. The horizon is
looked for in the picture near the place the attitude gives, because at 50 m one pixel is already 6
m.
"""

import math

import cv2
import numpy as np

from .frames import rotation, wrap

CLASSES = ("boat", "head", "buoy")
W, H = 640, 360
FOCAL = W / 2 / math.tan(math.radians(70.42) / 2)  # Logitech C920: 70.42 degrees wide
# Five cameras in a ring on the mast, 72 degrees apart, so that nothing comes near unseen (COLREG
# Rule 5). Place from the CAD: x forward, y port, z over the water.
CAMERAS = {
    n: (
        (0.150 + 0.125 * math.cos(math.radians(a)), 0.125 * math.sin(math.radians(a)), 0.992),
        math.radians(a),
    )
    for n, a in (
        ("depan", 0), ("kiri", 72), ("kanan", -72), ("buritan_kiri", 144), ("buritan_kanan", -144)
    )
}
HALF_FOV = math.radians(70.42) / 2
# the sea horizon lies 1.76 minutes of arc times the root of the eye height (m) below the
# horizontal
DIP = math.radians(1.76 / 60) * math.sqrt(0.99)


class Detector:
    """YOLOv8n through OpenCV on the processor. Takes the usual ONNX file and the one from
    vision/siapkan_onnx.py.
    """

    def __init__(self, path, confidence=0.30, overlap=0.5, threads=None):
        if threads:
            cv2.setNumThreads(threads)
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self.names = self.net.getUnconnectedOutLayersNames()
        self.confidence, self.overlap = confidence, overlap
        self.bins = np.arange(16, dtype=np.float32)

    def __call__(self, bgr):
        """List of (class number, score, x0, y0, x1, y1) in pixels."""
        h, w = bgr.shape[:2]
        pad = np.full((384, 640, 3), 114, np.uint8)
        scale = min(640 / w, 384 / h)
        nw, nh = round(w * scale), round(h * scale)
        top, left = (384 - nh) // 2, (640 - nw) // 2
        pad[top:top + nh, left:left + nw] = (
            bgr
            if (nw, nh) == (w, h)
            else cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        )
        self.net.setInput(cv2.dnn.blobFromImage(pad, 1 / 255.0, swapRB=True))
        out = self.net.forward(self.names)
        box, score = self._raw(out) if len(out) == 6 else self._full(out[0])
        kind = score.argmax(1)
        best = score[np.arange(len(kind)), kind]
        found = []
        for c in range(3):
            i = np.nonzero((kind == c) & (best > self.confidence))[0]
            if not len(i):
                continue
            b = box[i]
            keep = cv2.dnn.NMSBoxes(
                [(float(x0), float(y0), float(x1 - x0), float(y1 - y0)) for x0, y0, x1, y1 in b],
                best[i].astype(float).tolist(),
                self.confidence,
                self.overlap,
            )
            for k in np.array(keep).ravel():
                x0, y0, x1, y1 = b[k]
                found.append(
                    (
                        c,
                        float(best[i[k]]),
                        max(0.0, float(x0 - left) / scale),
                        max(0.0, float(y0 - top) / scale),
                        min(float(w), float(x1 - left) / scale),
                        min(float(h), float(y1 - top) / scale),
                    )
                )
        return found

    def _full(self, o):
        o = o.reshape(o.shape[-2], o.shape[-1])
        o = o.T if o.shape[0] < o.shape[1] else o
        c, s = o[:, :2], o[:, 2:4] / 2
        return np.hstack([c - s, c + s]), o[:, 4:]

    def _raw(self, outs):
        """Boxes from the three output grids: each side is the mean of a distribution over 16
        steps.
        """
        boxes, scores = [], []
        sides = {o.shape[-1]: o for o in outs if o.shape[1] == 64}
        for w, o in ((o.shape[-1], o) for o in outs if o.shape[1] == 3):
            stride, h = 640 // w, o.shape[2]
            s = 1 / (1 + np.exp(-o.reshape(3, h * w).T))
            i = np.nonzero(s.max(1) > self.confidence)[0]
            d = sides[w].reshape(64, h * w).T[i].reshape(-1, 4, 16)
            d = np.exp(d - d.max(2, keepdims=True))
            d = (d / d.sum(2, keepdims=True)) @ self.bins
            cx, cy = i % w + 0.5, i // w + 0.5
            boxes.append(
                np.stack([cx - d[:, 0], cy - d[:, 1], cx + d[:, 2], cy + d[:, 3]], 1) * stride
            )
            scores.append(s[i])
        return np.concatenate(boxes), np.concatenate(scores)


# Horizon

def horizon(gray, up, reach=22, step=6):
    """Looks for the line between sky and sea near the one that follows from the attitude.

    up: vertical direction in camera axes (x forward, y left, z up). Returns the corrected vertical
    and the shift in pixels, or (up, nan).
    """
    cols = np.arange(4, W - 4, step)
    y = -(cols + 0.5 - W / 2) / FOCAL
    # row of the expected horizon in every column
    want = H / 2 + FOCAL * (up[0] + up[1] * y) / up[2]
    ok = (want > reach + 6) & (want < H - reach - 6)
    if ok.sum() < 30:
        return up, float("nan")
    cols, want = cols[ok], want[ok]
    low = cv2.blur(gray, (7, 1)).astype(np.float32)
    total = np.vstack([np.zeros((1, W), np.float32), np.cumsum(low, 0)])
    rows = np.arange(-reach, reach + 1)
    r = np.round(want).astype(int)[None] + rows[:, None]
    n = 4
    above = (total[r, cols] - total[r - n, cols]) / n
    below = (total[r + n, cols] - total[r, cols]) / n
    edge = np.abs(above - below)
    best = edge.argmax(0)
    strong = edge[best, np.arange(len(cols))]
    found = r[best, np.arange(len(cols))].astype(float)
    good = strong > max(3.0, 0.35 * np.median(strong))
    if good.sum() < 25:
        return up, float("nan")
    x, z = (cols[good] + 0.5 - W / 2) / FOCAL, (found[good] - H / 2) / FOCAL
    rng = np.random.default_rng(1)
    top, line = 0, None
    for _ in range(60):
        i, j = rng.integers(len(x), size=2)
        if abs(x[i] - x[j]) < 0.2:
            continue
        m = (z[i] - z[j]) / (x[i] - x[j])
        k = z[i] - m * x[i]
        n_in = np.count_nonzero(np.abs(z - m * x - k) < 1.2 / FOCAL)
        if n_in > top:
            top, line = n_in, (m, k)
    if line is None or top < 0.45 * len(cols):
        return up, float("nan")
    inlier = np.abs(z - line[0] * x - line[1]) < 1.5 / FOCAL
    m, k = np.polyfit(x[inlier], z[inlier], 1)
    k -= DIP
    new = np.array([k, -m, 1.0])  # rays (1, y, z) on the horizon: z = m y - k with y = -x
    new /= np.linalg.norm(new)
    return new, float(FOCAL * (k - up[0] / up[2]))


# From boxes to directions

def camera_axes(name, attitude):
    """Rotation from camera axes to the local frame."""
    c, s = math.cos(CAMERAS[name][1]), math.sin(CAMERAS[name][1])
    return rotation(*attitude) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def camera_place(name, attitude, position):
    """Where the camera is: x, y local and height over mean sea level."""
    return np.asarray(position, float) + rotation(*attitude) @ np.array(CAMERAS[name][0])


def direction(u, v, up, forward):
    """Pixel -> azimuth in the local frame and angle below the horizon. forward: azimuth of the
    camera axis.
    """
    ray = np.array([1.0, -(u - W / 2) / FOCAL, -(v - H / 2) / FOCAL])
    ray /= np.linalg.norm(ray)
    axis = np.array([1.0, 0, 0]) - up[0] * up
    flat = ray - (ray @ up) * up
    return (
        wrap(forward + math.atan2(up @ np.cross(axis, flat), axis @ flat)),
        -math.asin(max(-1, min(1, ray @ up))),
    )


# Edges of the boxes, measured with uji/kalibrasi_kamera.py: size of the box (px) -> how far YOLO
# puts the lower edge under the true water line; the sides are half a pixel out.
LOWER = {
    0: ([10, 15, 24, 45, 120], [1.1, 1.0, 1.5, 1.7, 2.3]),
    2: ([10, 24, 45, 120], [0.7, 0.8, 1.0, 1.9]),
}
CUT_LOWER = 1.5  # px, how much lower still it is when the border of the picture cuts the hull off
# wind sensors on the stern poles: left, right, top
OWN_PARTS = {"buritan_kiri": (28, 150, 210), "buritan_kanan": (525, 562, 193)}


def clean(found, name):
    """Takes away what is no vessel of its own - a person or a stem inside a boat, the wind sensors
    of Jaladhi, a leg of a platform - and sets the edges right.
    """
    out = []
    for f in found:
        c, score, x0, y0, x1, y1 = f
        if c != 1:
            part = OWN_PARTS.get(name)
            if (
                part
                and part[0] - 10 < (x0 + x1) / 2 < part[1] + 10
                and x1 - x0 < 1.35 * (part[1] - part[0])
                and y1 > part[2] + 20
            ):
                continue
            # at the border, out of the picture at the top: no hull is that tall and narrow
            if c == 0 and y0 < 2 and (x0 < 2 or x1 > W - 2) and y1 - y0 > 5 * (x1 - x0):
                continue
            area = (x1 - x0) * (y1 - y0)
            if any(
                b[0] == 0
                and (b[4] - b[2]) * (b[5] - b[3]) > 2 * area
                and b[5] - y1 > 1.5
                and (
                    max(0, min(x1, b[4]) - max(x0, b[2])) * max(0, min(y1, b[5]) - max(y0, b[3]))
                    > 0.7 * area
                )
                for b in found
                if b is not f
            ):
                continue
            size = math.sqrt(area)
            if y1 < H - 1:
                y1 -= float(np.interp(size, *LOWER[c]))
            x0, x1 = x0 + 0.5 if x0 > 1 else x0, x1 - 0.5 if x1 < W - 1 else x1
        out.append((c, score, x0, y0, x1, y1))
    return out


def objects(found, name, attitude, gray=None, vertical=None):
    """YOLO boxes -> boats and buoys with directions; a bow (class head) is given to the boat it
    lies in.

    vertical: direction of the vertical in camera axes when it is already known.
    """
    axes = camera_axes(name, attitude)
    up, forward = axes[2], math.atan2(axes[1, 0], axes[0, 0])
    shift = float("nan")
    if vertical is not None:
        up, shift = vertical, 0.0  # the Monte Carlo test has no picture to look at
    elif gray is not None:
        up, shift = horizon(gray, up)
    out = []
    heads = [f for f in found if f[0] == 1]
    for c, score, x0, y0, x1, y1 in found:
        if c == 1:
            continue
        mid = (x0 + x1) / 2
        # When the camera leans, the water line of a wide hull runs aslant through the picture and
        # the box ends at its lower corner, not below its middle. The factor holds for the hulls of
        # cad/vessels.py (0.7 +- 0.1, no bias left and a third of the scatter).
        # a box that ends this close to the border goes on outside the picture
        edge = 4 + 0.04 * (x1 - x0)
        cut_left, cut_right = x0 < edge, x1 > W - edge
        lower = y1 - (
            0.7 * abs(up[1] / up[2]) * (x1 - x0) / 2 + CUT_LOWER * (cut_left or cut_right)
            if y1 < H - 1
            else 0.0
        )
        az, down = direction(mid, lower, up, forward)
        left = direction(x0, (y0 + y1) / 2, up, forward)[0]
        right = direction(x1, (y0 + y1) / 2, up, forward)[0]
        o = dict(
            kind=CLASSES[c],
            score=score,
            camera=name,
            azimuth=az,
            depression=down,
            half_width=wrap(left - right) / 2,
            cut_left=cut_left,
            cut_right=cut_right,
            bow_seen=False,
            bow_offset=0.0,
            box=[int(round(q)) for q in (x0, y0, x1, y1)],
        )
        if c == 0:
            best = 0.5
            for _, _, a0, b0, a1, b1 in heads:
                inside = (
                    max(0, min(a1, x1 + 3) - max(a0, x0 - 3))
                    * max(0, min(b1, y1 + 3) - max(b0, y0 - 3)) / max((a1 - a0) * (b1 - b0), 1)
                )
                if inside > best and (a1 - a0) < 0.9 * (x1 - x0 + 6):
                    best = inside
                    o["bow_seen"] = True
                    o["bow_offset"] = float(
                        np.clip(((a0 + a1) / 2 - mid) / max((x1 - x0) / 2, 1), -1, 1)
                    )
        out.append(o)
    return out, shift
