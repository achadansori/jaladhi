"""The shots of the video. The vessels move as they did in the recorded test runs
(evaluation/results/gazebo_*.npz); only the camera, the light, the wake and the two wind models are
new.

    python3 video/gazebo/shots.py [name ...]

Writes video/recordings/<name>.mp4 and <name>.npz (camera and vessels at every picture).
"""

import math
import pathlib
import subprocess
import sys
import time

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

import film_world as fw
import recorder
import water
from projection import rotation

HERE = pathlib.Path(__file__).resolve().parent
OUT, WORLDS = HERE.parent / "recordings", pathlib.Path("~/.ros/jaladhi/film").expanduser()
LEAD = 0.5  # Gazebo needs a few pictures to load everything
DAY = dict(azimuth=20.0, elevation=40.0, cloud=0.44, haze=0.12, deep=(0.008, 0.080, 0.096))
GOLD = dict(azimuth=200.0, elevation=9.5, cloud=0.40, haze=0.10, deep=(0.010, 0.060, 0.075))
LOW = dict(azimuth=252.0, elevation=33.0, cloud=0.50, haze=0.10)


def smooth(x):
    return x * x * (3 - 2 * x)


def ease(t, a, b):
    return smooth(np.clip((t - a) / (b - a), 0, 1))


def mix(a, b, p):
    return (
        np.asarray(a, float) * (1 - np.asarray(p)[..., None])
        + np.asarray(b, float) * np.asarray(p)[..., None]
    )


def recorded(name, k=None, turn=0.0):
    """x, y, yaw at time T of Jaladhi (k None) or of another vessel in a recorded run; 'turn'
    rotates the whole run.
    """
    d = np.load(HERE.parents[1] / f"evaluation/results/gazebo_{name}.npz", allow_pickle=True)
    T, q = d["log"][:, 0], d["log"][:, 1:4] if k is None else d["crafts"][:, k, :3]
    q = np.column_stack([q[:, 0], q[:, 1], np.unwrap(q[:, 2])])
    f = CubicSpline(T, gaussian_filter1d(q, 2.0, axis=0))
    c, s = math.cos(turn), math.sin(turn)

    def at(t):
        x, y, a = f(np.clip(t, T[0], T[-1])).T
        return np.column_stack([c * x - s * y, s * x + c * y, a + turn])

    return at


class Shot:
    def __init__(self, seconds, sea, sky, T0=0.0, rate=1.0, fov=1.0, wind=None, ripple=1.0):
        self.tau = np.arange(-LEAD, seconds + 0.2, 1 / fw.FPS)
        self.seconds = seconds
        self.T0 = T0
        self.rate = rate
        self.fov = fov
        self.sky = {**DAY, **sky}
        self.ripple = ripple
        self.T = T0 + rate * self.tau
        self.s = fw.state(sea, T0 - LEAD, wind)
        self.tracks, self.wake, self.extra = {}, [], ""

    def vessel(self, name, model, at):
        x, y, a = at(self.T).T
        self.tracks[name] = (
            model,
            np.column_stack(
                [
                    self.tau + LEAD,
                    x,
                    y,
                    *fw.ride(self.s["waves"], model, self.tau + LEAD, x, y, a),
                    a,
                ]
            ),
        )
        if model in water.SHAPE:
            k = np.arange(-50.0, self.rate * self.tau[-1] + 1.0, 1.0)
            self.wake.append((model, np.column_stack([k, at(self.T0 + k)[:, :2]]), float(a[0])))
        return np.column_stack([x, y, 0 * x])

    def thing(self, name, model, x, y, z=0.0, yaw=0.0, spin=0.0):
        n = len(self.tau)
        self.tracks[name] = (
            model,
            np.column_stack(
                [
                    self.tau + LEAD, np.full(n, x), np.full(n, y), np.full(n, z), spin * self.tau,
                    np.zeros(n), np.full(n, yaw),
                ]
            ),
        )

    def turbine(self, name, x, y, yaw, wind, phase=0.0):
        """Tip speed ratio 7.5: the rotor turns in step with the wind. The rotor sits 5.2 m in
        front of the tower.
        """
        self.thing(name, "turbine", x, y, 0, yaw)
        self.thing(
            name + "_rotor", "rotor", x + 5.2 * math.cos(yaw), y + 5.2 * math.sin(yaw), 90.2, yaw,
            7.5 * wind / 63,
        )
        self.tracks[name + "_rotor"][1][:, 4] += phase

    def look(self, eye, target):
        eye = np.broadcast_to(eye, (len(self.tau), 3))
        target = np.broadcast_to(target, (len(self.tau), 3))
        self.cam = np.column_stack([self.tau + LEAD, eye, *fw.aim(eye, target)])


def frame(s, a, b, az, el, wide, high, near):
    """Eye and target for every picture, so that a and b stay inside the given pixels; never closer
    than 'near' metres.
    """
    eye, target = np.empty((len(az), 3)), np.empty((len(az), 3))
    c, d = (a[0] + b[0]) / 2, 90.0
    f = fw.W / 2 / math.tan(s.fov / 2)
    for i in range(len(az)):
        ahead = np.array(
            [
                math.cos(az[i]) * math.cos(el[i]),
                math.sin(az[i]) * math.cos(el[i]),
                -math.sin(el[i]),
            ]
        )
        left = np.array([-math.sin(az[i]), math.cos(az[i]), 0])
        for _ in range(60):
            q = fw.project((*(c - d * ahead), 0, el[i], az[i]), s.fov, np.array([a[i], b[i]]))
            u, v = q[:, 0], q[:, 1]
            grow = max(
                (u.max() - u.min()) / (wide[1] - wide[0]),
                (v.max() - v.min()) / (high[1] - high[0]),
            )
            d = max(near, d * (0.5 + 0.5 * grow))
            c = (
                c - 0.5 * left * ((u.max() + u.min()) - sum(wide)) / 2 * d / f
                - (
                    0.5 * np.array([math.cos(az[i]), math.sin(az[i]), 0])
                    * ((v.max() + v.min()) - sum(high)) / 2 * d / f / math.sin(el[i])
                )
            )
        eye[i], target[i] = c - d * ahead, c
    return eye, target


def steady(p, sigma=1.2):
    return gaussian_filter1d(p, sigma * fw.FPS, axis=0, mode="nearest")


# The shots

def opening():
    """Jaladhi comes along in the evening light."""
    s = Shot(3.4, "strait_waves", GOLD, T0=344.0, fov=0.92)
    p = steady(s.vessel("jaladhi", "jaladhi", recorded("survey")))
    q = ease(s.tau, -0.5, 3.8)
    s.look(
        p + mix((5.6, 2.9, 0.62), (4.3, 2.1, 0.50), q),
        p + mix((0.65, -0.12, 0.80), (0.32, -0.15, 0.74), q),
    )
    return s


def turbines():
    """Two turbines, one in a little less wind."""
    s = Shot(4.0, "strait_waves", dict(azimuth=250.0, elevation=38.0, cloud=0.46), fov=0.80)
    s.turbine("t1", 520, 108, math.radians(192), 7.0, 0.35)
    s.turbine("t2", 520, -82, math.radians(192), 6.0, 0.9)
    q = ease(s.tau, -0.5, 5.0)
    s.look(mix((0, 0, 9), (24, 0, 14), q), mix((520, 0, 86), (520, 0, 86), q))
    return s


def wind_farm():
    """Past a turbine at the height of its hub."""
    s = Shot(2.4, "strait_waves", LOW, fov=0.95)
    for i, (x, y) in enumerate(
        ((0, 0), (330, 190), (420, -140), (760, 60), (820, 420), (900, -330))
    ):
        s.turbine(f"t{i}", x, y, math.radians(205), 8.0, 0.55 + 0.9 * i)
    q = ease(s.tau, -1.0, 3.4)
    s.look(mix((-196, -70, 104), (-176, -34, 74), q), mix((20, 34, 72), (20, 40, 76), q))
    return s


def mast():
    """From the top of the mast down to Jaladhi at its foot."""
    s = Shot(
        5.6, "strait_waves", dict(azimuth=215.0, elevation=34.0, cloud=0.46), T0=346.0, fov=0.95
    )
    run = recorded("survey")
    end = run(np.array([s.T0 + 5.0]))[0]

    def at(t):
        return run(t) - [end[0] - 11.0, end[1] + 9.0, 0]

    p = steady(s.vessel("jaladhi", "jaladhi", at))
    s.thing("mast", "mast", 0, 0, 0, 0.5)
    q, r = ease(s.tau, 0.9, 4.9), ease(s.tau, 0.5, 2.7)
    top, low = np.array([-54.0, -46.0, 105.0]), p + np.array([-3.7, -3.4, 0.95])
    z = np.exp(np.log(top[2]) * (1 - q) + np.log(low[:, 2]) * q)
    eye = mix(top, low, q)
    eye[:, 2] = z
    s.look(eye, mix((0, 6, 89), p + np.array([0.3, 0.9, 0.70]), r))
    return s


def measuring():
    """From the side while it measures; the wind blows from the left, from the south as at the
    example site.
    """
    s = Shot(
        6.2,
        "strait_calm",
        dict(azimuth=-38.0, elevation=36.0, cloud=0.50),
        T0=60.0,
        fov=0.86,
        wind=(5.2, 180),
    )
    p = steady(s.vessel("jaladhi", "jaladhi", recorded("crossing_left_yields", turn=math.pi / 2)))
    q, r = ease(s.tau, -0.5, 2.2), ease(s.tau, 2.45, 3.65)
    # then the camera backs off until 37 m of depth fit under the vessel
    far = np.exp(np.log(4.7) * (1 - r) + np.log(113.0) * r)
    eye = (
        p + mix((0, -1.0, 0.72), (0, 0.0, 0.46), q)
        + np.column_stack([far + 0.5 * (1 - q), 0 * far, 0.35 * r])
    )
    tilt = np.radians(0.9 * (1 - r) + -7.5 * r)
    s.look(
        eye,
        np.column_stack(
            [
                eye[:, 0] - 10,
                p[:, 1] * 1.0 + (eye[:, 1] - p[:, 1]) * (1 - 10 / far) + 0.12 * (1 - r),
                eye[:, 2] + 10 * np.tan(tilt),
            ]
        ),
    )
    return s


def camera():
    """What the camera in front sees of the crossing boat."""
    s = Shot(3.4, "strait_calm", DAY, T0=26.5, rate=2.2, fov=1.22906)
    s.vessel("jaladhi", "jaladhi", recorded("crossing_right"))
    s.vessel("fishing_boat", "fishing_boat", recorded("crossing_right", 0))
    k = s.tracks["jaladhi"][1]
    r = np.array([rotation(*row[4:7]) for row in k])
    eye = k[:, 1:4] + np.einsum("nij,j->ni", r, np.array([0.275, 0.0, 0.9921]))
    s.cam = np.column_stack([k[:, 0], eye, k[:, 4:7]])
    return s


def sensors():
    """A buoy near and a boat far away: the LiDAR reaches the one, the cameras the other."""
    s = Shot(3.4, "strait_calm", dict(azimuth=110.0, elevation=42.0), T0=8.9, rate=1.0, fov=0.95)
    p = steady(s.vessel("jaladhi", "jaladhi", recorded("paper")))
    s.vessel("buoy", "mooring_buoy", recorded("paper", 0))
    s.vessel("fishing_boat", "fishing_boat", recorded("paper", 1))
    q = ease(s.tau, -0.5, 3.8)
    s.look(
        p + mix((17.0, 1.0, 8.4), (15.5, 1.6, 7.6), q),
        p + mix((-12.0, 2.4, 0.0), (-12.5, 2.8, 0.0), q),
    )
    return s


def avoiding():
    """Both vessels from above; the picture closes in as they do."""
    s = Shot(
        5.6,
        "strait_calm",
        dict(azimuth=150.0, elevation=44.0, haze=0.03, deep=(0.008, 0.078, 0.112)),
        T0=4.0,
        rate=10.5,
        fov=0.95,
    )
    a = s.vessel("jaladhi", "jaladhi", recorded("crossing_right"))
    b = s.vessel("fishing_boat", "fishing_boat", recorded("crossing_right", 0))
    az = np.radians(-24 + 16 * ease(s.tau, 0.5, 5.2))
    el = np.radians(36 - 4 * ease(s.tau, 1.5, 5.0))
    eye, target = frame(s, a, b, az, el, (520, 1430), (360, 860), 23.0)
    s.look(steady(eye, 0.35), steady(target, 0.35))
    return s


def ending():
    """Turbines in the evening sun, Jaladhi on its way."""
    s = Shot(4.6, "strait_waves", {**GOLD, "azimuth": 179.0}, T0=344.0, fov=0.98)
    run = recorded("survey")
    p0 = run(np.array([s.T0]))[0]
    p = steady(s.vessel("jaladhi", "jaladhi", lambda t: turned(run(t) - p0, math.radians(214))))
    for i, (x, y) in enumerate(((-430, 150), (-560, 20), (-700, 330), (-820, 180), (-900, -40))):
        s.turbine(f"t{i}", x, y, math.radians(-14), 6.6, 0.7 * i)
    q = ease(s.tau, -0.5, 5.4)
    s.look(
        p + mix((4.9, 1.7, 0.70), (7.6, 3.0, 1.9), q),
        p + mix((-3.0, 0.9, 1.25), (-6.0, 0.4, 1.55), q),
    )
    return s


def turned(k, a):
    c, s = math.cos(a), math.sin(a)
    return np.column_stack([c * k[:, 0] - s * k[:, 1], s * k[:, 0] + c * k[:, 1], k[:, 2] + a])


SHOTS = {
    f.__name__: f for f in (
        opening, wind_farm, turbines, mast, measuring, camera, sensors, avoiding, ending
    )
}


def record(name):
    t0, s = time.time(), SHOTS[name]()
    OUT.mkdir(exist_ok=True)
    world = fw.build(
        WORLDS / name,
        s.s,
        s.sky,
        s.fov,
        s.tracks,
        s.cam,
        extra=s.extra,
        water=water.patch(s.wake, s.ripple, s.rate, LEAD) if s.wake else None,
    )
    n, first = round(s.seconds * fw.FPS), round(LEAD * fw.FPS)
    p = subprocess.Popen(
        [
            "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{fw.W}x{fw.H}", "-r", str(fw.FPS), "-i", "-",
            "-vf", "scale=out_color_matrix=bt709:out_range=tv",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "13", "-pix_fmt", "yuv420p",
            "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709",
            "-color_range", "tv", str(OUT / f"{name}.mp4"),
        ],
        stdin=subprocess.PIPE,
    )
    got = []
    for when, im in recorder.frames(world, first + n, name):
        i = round(when * fw.FPS)
        if i >= first and i < first + n:
            p.stdin.write(im.tobytes())
            got.append(i)
    p.stdin.close()
    p.wait()
    if got != list(range(first, first + n)):
        raise RuntimeError(f"{name}: pictures missing, {len(got)} of {n}")
    keep = slice(first, first + n)
    np.savez_compressed(
        OUT / f"{name}.npz",
        tau=s.tau[keep],
        T=s.T[keep],
        fov=s.fov,
        cam=s.cam[keep, 1:],
        **{k: v[1][keep, 1:] for k, v in s.tracks.items()},
    )
    print(f"{name}: {n} pictures, {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    for q in sys.argv[1:] or SHOTS:
        record(q)
