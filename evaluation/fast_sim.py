"""One run without Gazebo: the same vessel physics (C++), the same autopilot and the same decisions
as in ROS, with a model of what YOLO and the LiDAR see.

The model of the camera projects the hull points of the CAD models, so boxes, bows and water lines
are where they would be in a picture; how often YOLO finds an object of a given size, and how far
its edges are off, comes from the measured results in vision/model/detection.json.
"""

import ctypes
import functools
import json
import math
import pathlib
import sys
import tempfile

import numpy as np
from scipy.spatial import ConvexHull

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
SRC = ROOT / "ros2_ws" / "src"
for p in (ROOT / "analysis", SRC / "jaladhi_control", SRC / "jaladhi_gazebo" / "scripts"):
    sys.path.insert(0, str(p))

import sea_state  # noqa: E402
import simulation  # noqa: E402
from jaladhi_control import devices, lidar, vision  # noqa: E402
from jaladhi_control.frames import rotation, to_geodetic, wrap  # noqa: E402
from jaladhi_control.navigator import Navigator  # noqa: E402
from jaladhi_control.pixhawk import Pixhawk, channels  # noqa: E402
from simulation import C, LIB, _p  # noqa: E402

LIB.jal_traffic.restype = ctypes.c_void_p
BOW = {"fishing_boat": (3.64, 1.8), "jukung": (1.97, 0.5), "tug": (6.70, 3.9)}
CLASS = {
    "fishing_boat": 0, "jukung": 0, "tug": 0, "red_buoy": 2, "green_buoy": 2,
    "mooring_buoy": 2, "platform": None,
}
SIZE = {
    "fishing_boat": (11.9, 3.4, 0.16),
    "jukung": (6.9, 3.7, 0.25),
    "tug": (22.0, 7.5, 0.08),
    "red_buoy": (2.4, 2.4, 0.0),
    "green_buoy": (2.4, 2.4, 0.0),
    "mooring_buoy": (1.2, 1.2, 0.0),
    "platform": (18.0, 18.0, 0.0),
}
OWN_HULL = np.array([[0.9, 0.45], [-0.9, 0.45], [-0.9, -0.45], [0.9, -0.45]])


# Geometry of the other vessels

def body(points):
    """Corners and edges of the convex hull."""
    q = ConvexHull(points)
    number = np.full(len(points), -1)
    number[q.vertices] = np.arange(len(q.vertices))
    e = np.sort(number[q.simplices][:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), 1)
    return points[q.vertices], np.unique(e, axis=0)


@functools.lru_cache(maxsize=None)
def outline(model):
    """Bodies that make up the picture (hull above water, bow) as points and edges, and the outline
    seen from above for distances and for the LiDAR.
    """
    tri = np.load(
        SRC / "jaladhi_gazebo" / "models" / model / "meshes" / "triangles.npy"
    ).astype(float)
    v = tri.reshape(-1, 3)
    line = []  # where the hull cuts the water
    for a, b in ((0, 1), (1, 2), (2, 0)):
        p, q = tri[:, a], tri[:, b]
        cut = p[:, 2] * q[:, 2] < 0
        f = p[cut, 2] / (p[cut, 2] - q[cut, 2])
        line.append(p[cut] + f[:, None] * (q[cut] - p[cut]))
    top = np.concatenate([v[v[:, 2] >= 0], *line])
    hull, bow = body(top), None
    if model in BOW:
        x, half = BOW[model]
        bow = body(top[(top[:, 0] > x) & (np.abs(top[:, 1]) < half)])
    low = v[(v[:, 2] > -0.3) & (v[:, 2] < 1.5), :2]
    beam = v[(v[:, 2] > 0.35) & (v[:, 2] < 0.8), :2]

    def ring(p):
        return p[ConvexHull(p).vertices]

    return hull, bow, ring(low), ring(beam) if len(beam) > 5 else ring(low)


def placed(poly, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return poly @ np.array([[c, s], [-s, c]]) + (x, y)


def to_polygon(points, poly):
    """Distance of points to the edge of a convex polygon, 0 inside."""
    a, b = poly, np.roll(poly, -1, 0)
    d = b - a
    q = points[:, None] - a[None]
    f = np.clip((q * d).sum(2) / np.maximum((d * d).sum(1), 1e-12), 0, 1)
    r = np.linalg.norm(q - f[..., None] * d, axis=2).min(1)
    side = d[:, 0] * q[..., 1] - d[:, 1] * q[..., 0]
    inside = (side >= 0).all(1) | (side <= 0).all(1)
    return np.where(inside, 0.0, r)


def clearance(own, model, x, y, yaw):
    """Free water between the hulls m; own: x, y, yaw."""
    a, b = placed(OWN_HULL, *own), placed(outline(model)[2], x, y, yaw)
    return float(min(to_polygon(a, b).min(), to_polygon(b, a).min()))


# What YOLO would give

class Yolo:
    """Chance to find an object from its size in the picture, and scatter of the box edges."""

    DEFAULT = dict(
        boat=dict(half=9.0, width=2.0, top=0.97),
        buoy=dict(half=8.0, width=2.0, top=0.97),
        head=dict(half=9.0, width=2.5, top=0.9),
        edge=0.9,
        relative=0.015,
        score=0.75,
    )

    # Share of the pictures in which the bow is found although the boat points away, seen from
    # 105-120, 120-150 and 150-180 degrees off the bow (evaluation/camera_calibration.py)
    BEHIND = {
        "fishing_boat": (0.96, 0.34, 0.02), "jukung": (0.74, 0.69, 0.11), "tug": (0.95, 0.31, 0.17)
    }

    def __init__(self, seed=0):
        self.rng, self.slow = np.random.default_rng(seed), {}
        f = ROOT / "vision" / "model" / "detection.json"
        self.m = {**self.DEFAULT, **(json.loads(f.read_text())["model"] if f.exists() else {})}

    def chance(self, kind, w, h):
        q = self.m[kind]
        return q["top"] / (1 + math.exp(-(math.sqrt(w * h) - q["half"]) / q["width"]))

    def look(self, name, pose, crafts):
        """pose: position and roll, pitch, yaw of the vessel origin; crafts: model, x, y, yaw, z.
        Returns boxes like Detector and the vertical in camera axes.
        """
        axes = vision.camera_axes(name, pose[1])
        eye = vision.camera_place(name, pose[1], pose[0])
        seen = []
        for k, (model, x, y, yaw, z) in enumerate(crafts):
            if CLASS[model] is None:
                continue
            r = math.hypot(x - eye[0], y - eye[1])
            if r > 260:
                continue
            hull, bow, _, _ = outline(model)
            boxes = [self._box(b, (x, y, z), yaw, eye, axes) if b else None for b in (hull, bow)]
            if boxes[0]:
                # from where we see it, 0: from ahead
                angle = abs(math.degrees(wrap(math.atan2(eye[1] - y, eye[0] - x) - yaw)))
                shown = (
                    1.0
                    if angle < 105 or model not in self.BEHIND
                    else self.BEHIND[model][int(angle > 120) + int(angle > 150)]
                )
                seen.append((r, model, boxes[0], boxes[1], shown, (name, k)))
        seen.sort(key=lambda q: q[0])
        found, taken = [], []
        for r, model, b, head, shown, key in seen:
            covered = (
                sum(max(0, min(b[2], t[2]) - max(b[0], t[0])) for t in taken if t[3] > b[3] - 2)
                / (b[2] - b[0])
            )
            taken.append(b)
            kind = "boat" if CLASS[model] == 0 else "buoy"
            if covered > 0.55 or self.rng.random() > self.chance(kind, b[2] - b[0], b[3] - b[1]):
                continue
            low = self._strip(key, b[2] - b[0]) if b[0] < 2 or b[2] > vision.W - 2 else 0.0
            found.append(self._blur(CLASS[model], (*b[:3], b[3] + low)))
            if head and self.rng.random() < shown * self.chance(
                "head", head[2] - head[0], head[3] - head[1]
            ):
                found.append(self._blur(1, head))
        # something on the water that is no vessel
        if self.rng.random() < self.m.get("false", 0.002):
            u, v = self.rng.uniform(0, 620), self.rng.uniform(175, 260)
            found.append(
                (
                    int(self.rng.choice([0, 2])), 0.45, u, v, u + self.rng.uniform(8, 30),
                    v + self.rng.uniform(6, 16),
                )
            )
        up = axes[2] + np.array([0.5, 0.0, 0.0]) / vision.FOCAL * self.rng.standard_normal()
        return found, up / np.linalg.norm(up)

    def _strip(self, key, width):
        """How much too low YOLO sees the water line of a hull that the border of the picture cuts
        off (px). Measured in recorded Gazebo runs: 1.2 px on the average, more scatter for a
        narrow strip, and the error lasts for about a second.
        """
        self.slow[key] = (
            0.6 * self.slow.get(key, self.rng.standard_normal()) + 0.8 * self.rng.standard_normal()
        )
        return vision.CUT_LOWER + (0.9 + 45 / max(width, 10)) * self.slow[key]

    VIEW = np.array(
        [
            [1, 0, 0],
            [vision.W / 2 / vision.FOCAL, 1, 0],
            [vision.W / 2 / vision.FOCAL, -1, 0],
            [vision.H / 2 / vision.FOCAL, 0, 1],
            [vision.H / 2 / vision.FOCAL, 0, -1],
        ]
    )

    def _box(self, shape, place, yaw, eye, axes):
        """Box around the part of a body that lies inside the picture."""
        c, s = math.cos(yaw), math.sin(yaw)
        q = (shape[0] @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + place - eye) @ axes
        side = q @ self.VIEW.T - (0.5, 0, 0, 0, 0)
        if (side < 0).all(0).any():
            return None
        a, b = side[shape[1][:, 0]], side[shape[1][:, 1]]
        with np.errstate(divide="ignore", invalid="ignore"):
            f = a / (a - b)
        start, end = np.where(a < 0, f, 0.0).max(1), np.where(b < 0, f, 1.0).min(1)
        ok = (start <= end) & ~((a < 0) & (b < 0)).any(1)
        if not ok.any():
            return None
        p, d = q[shape[1][ok, 0]], q[shape[1][ok, 1]] - q[shape[1][ok, 0]]
        p = np.concatenate([p + start[ok, None] * d, p + end[ok, None] * d])
        u = vision.W / 2 - vision.FOCAL * p[:, 1] / p[:, 0]
        v = vision.H / 2 - vision.FOCAL * p[:, 2] / p[:, 0]
        x0 = max(u.min(), 0)
        x1 = min(u.max(), vision.W)
        y0 = max(v.min(), 0)
        y1 = min(v.max(), vision.H)
        return (x0, y0, x1, y1) if x1 - x0 > 2 and y1 - y0 > 2 else None

    def _blur(self, c, b):
        s = np.hypot(
            self.m["edge"],
            self.m["relative"] * np.array([b[2] - b[0], b[3] - b[1], b[2] - b[0], b[3] - b[1]]),
        )
        q = np.array(b) + s * self.rng.standard_normal(4)
        return (
            c,
            float(np.clip(self.m["score"] + 0.12 * self.rng.standard_normal(), 0.31, 0.95)),
            *np.clip(q, 0, (vision.W, vision.H, vision.W, vision.H)),
        )


def scan(pose, crafts, angles):
    """Exact ranges of the LiDAR to the outlines of the other vessels."""
    r = np.full(len(angles), np.inf)
    c, s = math.cos(pose[1][2]), math.sin(pose[1][2])
    ex, ey = pose[0][0] + c * lidar.MOUNT[0], pose[0][1] + s * lidar.MOUNT[0]
    for model, x, y, yaw, _ in crafts:
        if math.hypot(x - ex, y - ey) > 13 + SIZE[model][0] / 2 or CLASS[model] is None:
            continue
        p = placed(outline(model)[3], x, y, yaw) - (ex, ey)
        q = np.roll(p, -1, 0)
        a = angles + pose[1][2]
        dx, dy = np.cos(a)[:, None], np.sin(a)[:, None]
        e = q - p
        den = dx * e[:, 1] - dy * e[:, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (p[:, 0] * e[:, 1] - p[:, 1] * e[:, 0]) / den
            f = (p[:, 0] * dy - p[:, 1] * dx) / den
        t = np.where((t > 0.05) & (f >= 0) & (f <= 1), t, np.inf).min(1)
        r = np.minimum(r, t)
    return r


# One run

class Run:
    # s between two pictures that are looked at: 15 a second in all
    CAMERA = {n: 0.2 if n == "front" else 0.4 for n in vision.CAMERAS}
    ANGLES = np.linspace(-math.pi, math.pi, 1600, endpoint=False)

    def __init__(self, scenario, seed=1, avoid=True, sensors=(*vision.CAMERAS, "lidar"), sea=None):
        q = scenario
        self.q, self.seed, self.sensors = q, seed, sensors
        s = sea_state.state(sea or q["sea"], seed=seed)
        self.ship = simulation.Vessel()
        self.ship.sea(s["waves"], q.get("current", (0, 0)), s["wind"])
        x, y, yaw = q["start"]
        self.ship.place(x, y, yaw, speed=0.0)
        with tempfile.NamedTemporaryFile("w", suffix=".csv") as f:
            for c in q["crafts"]:
                length, beam, rate = SIZE[c["model"]]
                f.write(
                    "craft,%s,%s,%.2f,%.2f,%.3f,%.3f,%.3f,%.5f,%.3f,%.2f\n" % (
                        c["name"], c["model"], length, beam, rate, c["x"], c["y"], c["yaw"],
                        c.get("speed", 0), c.get("start", 0),
                    )
                )
                for p in c.get("route", ()):
                    f.write("route,%s,%.3f,%.3f,%.3f\n" % (c["name"], *p))
            f.flush()
            self.traffic = ctypes.c_void_p(LIB.jal_traffic(f.name.encode()))
        self.n = len(q["crafts"])
        self.buffer = np.zeros(6 * max(self.n, 1))
        k = 10 * seed
        self.mpu = devices.Mpu6000(k + 1)
        self.gps = devices.Here3(k + 2)
        self.mag = devices.Compass(k + 3)
        self.beam = devices.RplidarA2M12(k + 4)
        self.yolo = Yolo(k + 5)
        self.fcu = Pixhawk(imu=(0, 0, -self.ship.draught))
        self.nav = Navigator(speed=q.get("speed", 1.5), chart=q["chart"])
        self.nav.enabled = avoid
        self.log, self.view = [], []

    def __del__(self):
        if getattr(self, "traffic", None):
            LIB.jal_traffic_free(self.traffic)

    def others(self, t, dt, n):
        LIB.jal_traffic_run(
            self.traffic, ctypes.c_double(t), ctypes.c_double(dt), n, _p(self.buffer)
        )
        return self.buffer.reshape(-1, 6)[: self.n]

    def pose(self):
        o = self.ship.out
        roll, pitch, yaw = self.ship.euler
        r = rotation(roll, pitch, yaw)
        return (
            np.array([o[C["x"]], o[C["y"]], o[C["z"]]]) + r @ np.array([0, 0, self.ship.draught]),
            (float(roll), float(pitch), float(yaw)),
            r,
        )

    def run(self, limit=400.0):
        dt, i, t = 0.02, 0, 0.0
        pwm = np.full(4, 1500.0)
        due = {c: 0.03 + 0.05 * k for k, c in enumerate(self.CAMERA)}
        names = [c["model"] for c in self.q["crafts"]]
        craft = self.others(0.0, 1e-6, 1).copy()
        lift = np.zeros(self.n)
        sent = False
        end = None
        while t < limit:
            o = self.ship.run(pwm, dt)
            i += 1
            t = i * dt
            craft = self.others(t - dt, dt, 1)
            p, e, r = self.pose()
            gyro, acc = self.mpu(
                [o[C["p"]], o[C["q"]], o[C["r"]]],
                r.T @ (np.array([o[C["ax"]], o[C["ay"]], o[C["az"]]]) + (0, 0, 9.81)),
            )
            self.fcu.imu(t, gyro, acc)
            w = np.array([o[C["p"]], o[C["q"]], o[C["r"]]])
            if i % 6 == 0:
                q, v = self.gps(
                    p + r @ self.fcu.antenna,
                    np.array([o[C["vx"]], o[C["vy"]], o[C["vz"]]])
                    + r @ np.cross(w, self.fcu.antenna),
                )
                self.fcu.gnss(*to_geodetic(q[0], q[1]), q[2], v)
            if i % 5 == 0:
                self.fcu.compass(self.mag(e[2]))
            if t > 1.0 and not sent:
                sent = True
                self.fcu.override(t, channels(mode="GUIDED", arm=True))
                self.nav.odometry(t, self.fcu.state())
                self.nav.send(self.q["route"])
            if i % 5 == 0 and sent:
                s = self.fcu.state()
                self.nav.odometry(t, s)
                near = [
                    (names[k], craft[k, 0], craft[k, 1], craft[k, 2], lift[k])
                    for k in range(self.n)
                ]
                if i % 25 == 0 and self.n:
                    lift = self.ship.eta(craft[:, :2])
                for name, every in self.CAMERA.items():
                    if t >= due[name] and name in self.sensors:
                        due[name] += every
                        found, up = self.yolo.look(name, (p, e), near)
                        att = (s["roll"], s["pitch"], s["yaw"])
                        # the horizon in the picture gives the vertical; direction over ground
                        # comes from the estimated heading
                        objects, _ = vision.objects(found, name, att, vertical=up)
                        eye = vision.camera_place(name, att, (s["x"], s["y"], s["z"]))
                        self.nav.tracker.camera(
                            t, name, objects, eye, s["yaw"] + vision.CAMERAS[name][1]
                        )
                if i % 10 == 0 and "lidar" in self.sensors:
                    ideal = scan((p, e), near, self.ANGLES)
                    if np.isfinite(ideal).any():
                        shown = self.beam(ideal)
                        c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
                        self.nav.tracker.lidar(
                            t,
                            lidar.objects(
                                shown,
                                self.ANGLES,
                                (s["roll"], s["pitch"], s["yaw"]),
                                (s["x"], s["y"]),
                            ),
                            (s["x"] + c * lidar.MOUNT[0], s["y"] + sn * lidar.MOUNT[0]),
                        )
                want = self.nav.step(t)
                self.fcu.override(t, channels(*want) if want else channels(mode="HOLD"))
                if want is None and end is None:
                    end = t + 3.0
                room = [
                    clearance((p[0], p[1], e[2]), names[k], *craft[k, :3])
                    if math.hypot(craft[k, 0] - p[0], craft[k, 1] - p[1]) < 60
                    else math.hypot(craft[k, 0] - p[0], craft[k, 1] - p[1])
                    for k in range(self.n)
                ]
                self.log.append(
                    (
                        t,
                        p[0],
                        p[1],
                        e[2],
                        math.hypot(o[C["vx"]], o[C["vy"]]),
                        self.nav.offset,
                        self.nav.throttle,
                        self.nav.danger,
                        *room,
                    )
                )
                self.view.append(
                    (
                        craft[:, :4].copy(),
                        [
                            (tr.id, tr.kind, *tr.x[:4], tr.length, tr.sigma, tr.role)
                            for tr in self.nav.tracker.confirmed()
                        ],
                        self.nav.situation,
                    )
                )
            pwm = self.fcu.control(t, dt)
            if end and t > end:
                break
        self.log = np.array(self.log)
        return self


if __name__ == "__main__":
    import time
    import scenarios
    for name in sys.argv[1:] or list(scenarios.SCENARIOS):
        t0 = time.time()
        r = Run(scenarios.SCENARIOS[name]).run()
        a = r.log
        print(
            f"{name:20s} {a[-1, 0]:5.0f} s  finished {r.nav.route.done}  smallest hull distance "
            + ", ".join(
                f"{c['name']} {a[:, 8 + k].min():.1f}" for k, c in enumerate(r.q["crafts"])
            )
            + f"  ({time.time() - t0:.1f} s)"
        )
