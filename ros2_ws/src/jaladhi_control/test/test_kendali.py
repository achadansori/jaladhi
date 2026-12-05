"""Tests of the modules that work without ROS."""

import math
import pathlib
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from jaladhi_control import colreg, devices, lidar, nmea, vision  # noqa: E402
from jaladhi_control.estimator import Estimator  # noqa: E402
from jaladhi_control.frames import compass, rotation, to_geodetic, to_local, wrap  # noqa: E402
from jaladhi_control.guidance import Route  # noqa: E402
from jaladhi_control.navigator import Navigator  # noqa: E402
from jaladhi_control.pixhawk import Pixhawk, channels, mix  # noqa: E402
from jaladhi_control.sbmpc import Avoidance, Obstacle  # noqa: E402
from jaladhi_control.tracker import Track, Tracker  # noqa: E402

DEG = math.pi / 180


# Frames, NMEA, guidance

def test_frames():
    lat, lon = to_geodetic(1234.5, -987.6)
    assert to_local(lat, lon) == pytest.approx((1234.5, -987.6), abs=1e-6)
    assert compass(0) == 90 and compass(math.pi / 2) == 0 and compass(-math.pi / 2) == 180
    assert wrap(math.radians(350)) == pytest.approx(math.radians(-10))


def test_nmea():
    line = nmea.sentence("WIMWV", 214.0, "R", 4.4, "M", "A")
    assert nmea.parse(line + "\r\n") == ["WIMWV", "214.0", "R", "4.4", "M", "A"]
    assert nmea.parse(line.replace("214", "215")) is None and nmea.parse("WIMWV,1") is None
    # example from the literature
    assert nmea.checksum("GPGLL,5057.970,N,00146.110,E,142451,A") == "27"


def test_route():
    q = Route([(100, 0), (100, 50)], start=(0, 0))
    assert q.course(50, 0) == pytest.approx(0) and q.course(50, 5) < 0 < q.course(50, -5)
    # comes back at 50 degrees at most ...
    assert abs(q.course(50, 40)) == pytest.approx(q.STEEPEST)
    # ... unless the waypoint itself lies further back
    assert q.course(50, 500) == pytest.approx(math.atan2(-500, 50))
    assert not q.update(97, 0) and q.leg == 0
    q.update(99, 0.5)
    assert q.leg == 1 and q.direction() == pytest.approx(math.pi / 2)
    assert q.update(100.2, 49.5) and q.done


# Autopilot

def sail(seconds, bias=1.5, seed=1):
    """A vessel in waves that also starts from rest and turns: true motion and the readings of the
    devices.
    """
    g = np.random.default_rng(seed)
    arm, place = np.array([-0.6885, 0, 0.9]), np.array([-0.325, 0, 0.391])

    def f(t):
        return (
            np.array(
                [
                    1.5 * (t + 2 * math.exp(-t / 2) - 2) + 0.12 * math.sin(2 * t),
                    0.15 * math.sin(1.7 * t),
                    0.15 * math.sin(2 * t),
                ]
            ),
            (
                4 * DEG * math.sin(1.9 * t),
                3 * DEG * math.sin(2.2 * t + 1),
                0.4 * math.sin(0.1 * t),
            ),
        )

    h, dt = 1e-3, 0.02

    def r(t):
        return rotation(*f(t)[1])

    def at(t, lever):
        return f(t)[0] + r(t) @ lever

    mpu, gps = devices.Mpu6000(seed), devices.Here3(seed + 1)
    for i in range(round(seconds / dt)):
        t = i * dt
        w = (r(t).T @ r(t + h) - np.eye(3)) / h
        gyro = np.array([w[2, 1], w[0, 2], w[1, 0]])
        acc = r(t).T @ (
            (at(t + h, place) - 2 * at(t, place) + at(t - h, place)) / h ** 2 + (0, 0, 9.81)
        )
        out = dict(t=t, imu=mpu(gyro, acc), true=(f(t)[0], f(t)[1]))
        if i % 6 == 3:
            out["gnss"] = gps(at(t, arm), (at(t + h, arm) - at(t - h, arm)) / (2 * h))
        if i % 5 == 0:
            out["compass"] = f(t)[1][2] + bias * DEG + 0.6 * DEG * g.standard_normal()
        yield out


def test_estimator_tells_tilt_from_acceleration():
    e = Estimator((-0.6885, 0, 0.9), (-0.325, 0, 0.391))
    tilt, yaw, place = [], [], []
    for q in sail(60):
        e.predict(0.02, *q["imu"])
        if "gnss" in q:
            e.gnss(*q["gnss"])
        if "compass" in q:
            e.compass(q["compass"])
        if e.ready and q["t"] > 3:
            r = e.r
            roll = math.atan2(r[2, 1], r[2, 2])
            pitch = -math.asin(r[2, 0])
            heading = math.atan2(r[1, 0], r[0, 0])
            a = q["true"][1]
            tilt.append(math.hypot(roll - a[0], pitch - a[1]) / DEG)
            yaw.append(abs(wrap(heading - a[2])) / DEG)
            place.append(np.linalg.norm(e.origin()[0] - q["true"][0]))
    assert np.sqrt(np.mean(np.square(tilt))) < 0.4 and max(tilt) < 1.5
    assert np.mean(yaw[-500:]) < 1.5  # better than the compass alone
    assert np.sqrt(np.mean(np.square(place))) < 0.08


def pilot():
    """An autopilot at rest at the origin, heading east."""
    p = Pixhawk()
    for i in range(100):
        t = i * 0.02
        p.imu(t, np.zeros(3), np.array([0, 0, 9.81]))
        if i % 5 == 0:
            p.compass(0.0)
            q = np.array([-0.6885, 0, 0.9])
            p.gnss(*to_geodetic(q[0], q[1]), q[2], np.zeros(3))
    return p, t


def test_modes_and_failsafe():
    assert not Pixhawk().arm(True)[0] and not Pixhawk().set_mode("GUIDED")[0]  # no position yet
    p, t = pilot()
    assert not p.arm(True, 12.9)[0] and p.set_mode("TERBANG")[0] is False
    assert p.arm(True, 16.0)[0] and p.set_mode("GUIDED")[0]
    p.control(t, 0.02)
    p.override(t, channels(speed=1.5))
    assert p.control(t + 0.5, 0.02).mean() > 1600
    p.control(t + 1.4, 0.02)
    assert p.mode == "HOLD" and "berhenti" in p.note  # the Jetson fell silent
    p.control(t + 1.5, 0.02, 11.9)
    assert not p.armed and (p.control(t + 1.6, 0.02) == 1500).all()  # empty battery


def test_radio_takes_over():
    p, t = pilot()
    p.arm(True)
    p.set_mode("GUIDED")
    p.override(t, channels(speed=1.5))
    neutral = [1500, 0, 1500, 1500, 0, 0, 0, 0, 0, 0]
    p.radio(t, neutral)
    p.control(t, 0.02)
    assert p.mode == "GUIDED"
    # mode switch to MANUAL, stick forward
    p.radio(t + 0.1, [1500, 0, 1900, 1500, 1100, 0, 0, 0, 0, 0])
    p.override(t + 0.1, channels(rate=0.3, speed=1.5))
    assert p.mode == "MANUAL" and np.allclose(p.control(t + 0.12, 0.02), 1900)
    assert (p.control(t + 1.5, 0.02) == 1500).all()  # radio lost


def test_waiting_for_a_route_holds_the_place():
    p, t = pilot()
    p.arm(True)
    p.set_mode("GUIDED")
    p.override(t, channels())
    p.control(t, 0.02)
    p.anchor = (p.p[0] + 2.0, p.p[1], 0.0)
    assert p.control(t + 0.02, 0.02).min() > 1540 and p.mode == "GUIDED"


def test_mixing():
    assert np.allclose(mix(1, 0, 0), 1900) and np.allclose(mix(0, 0, 0), 1500)
    m = mix(1, 0, 0.5)
    # more thrust on starboard: turns to port
    assert m.max() <= 1900 and m[1] > m[0] and m[3] > m[2]
    assert np.allclose(mix(0, 1, 0), [1100, 1900, 1900, 1100])


# LiDAR

def test_lidar_on_water():
    angles = np.linspace(-math.pi, math.pi, 1600, endpoint=False)
    ideal = np.full(1600, np.inf)
    near = np.abs(angles - 0.5) < 0.05
    ideal[near] = 8.0
    ideal[np.abs(np.abs(angles) - math.pi) < 0.02] = 0.93  # own pole
    found = lidar.objects(
        devices.RplidarA2M12(1)(ideal), angles, (0, 0, math.pi / 2), (10.0, 20.0)
    )
    assert len(found) == 1
    q = found[0]
    c, s = math.cos(math.pi / 2), math.sin(math.pi / 2)
    x, y = lidar.MOUNT[0] + 8 * math.cos(0.5), 8 * math.sin(0.5)
    assert (
        math.hypot(q["center_x"] - (10 + c * x - s * y), q["center_y"] - (20 + s * x + c * y))
        < 0.35
    )
    assert lidar.correct(np.array([10.6]))[0] == pytest.approx(10.0)  # Table II of the paper


# Cameras

def sea(attitude, name="depan"):
    """A plain picture: bright sky, dark water."""
    up = vision.camera_axes(name, attitude)[2]
    u, v = np.meshgrid(np.arange(vision.W) + 0.5, np.arange(vision.H) + 0.5)
    ray = (
        up[0] + up[1] * -(u - vision.W / 2) / vision.FOCAL
        + up[2] * -(v - vision.H / 2) / vision.FOCAL
    )
    ray += vision.DIP * np.hypot(1, (u - vision.W / 2) / vision.FOCAL)
    picture = np.where(ray > 0, 200, 90).astype(np.uint8)
    return cv2.add(picture, np.random.default_rng(1).integers(0, 12, picture.shape, np.uint8)), up


@pytest.mark.parametrize("name", list(vision.CAMERAS))
def test_horizon_corrects_the_attitude(name):
    true = (4 * DEG, -3 * DEG, 0.6)
    picture, up = sea(true, name)
    wrong = vision.camera_axes(name, (3 * DEG, -2 * DEG, 0.6))[2]
    new, shift = vision.horizon(picture, wrong)
    assert math.isfinite(shift) and math.degrees(math.acos(min(1, new @ up))) < 0.06
    assert math.isnan(vision.horizon(np.full((vision.H, vision.W), 128, np.uint8), up)[1])


def test_direction_to_distance():
    """A boat at 60 m: the lower edge of its box gives the distance again."""
    attitude, height = (2 * DEG, 1 * DEG, 0.0), 0.992
    axes = vision.camera_axes("depan", attitude)
    p = np.array([60.0, 5.0, -height]) @ axes
    u, v = vision.W / 2 - vision.FOCAL * p[1] / p[0], vision.H / 2 - vision.FOCAL * p[2] / p[0]
    az, down = vision.direction(u, v, axes[2], 0.0)
    assert (
        math.degrees(abs(az - math.atan2(5, 60))) < 0.05
        and height / math.tan(down) == pytest.approx(math.hypot(60, 5), rel=0.01)
    )


def test_clean():
    boat = (0, 0.9, 100.0, 150, 200, 190)
    person = (2, 0.4, 130.0, 152, 142, 172)
    buoy = (2, 0.8, 150.0, 170, 165, 199)
    kept = vision.clean([boat, person, buoy], "depan")
    # the buoy in front of the boat stays, the person in the boat goes
    assert [f[0] for f in kept] == [0, 2] and kept[1][1] == 0.8
    assert kept[0][5] < 190 - 1  # lower edge moved up to the water line
    sensor = (0, 0.7, 18.0, 98, 150, 255)
    assert not vision.clean([sensor], "buritan_kiri") and vision.clean([sensor], "kiri")


def test_leaning_camera_and_wide_hull():
    """The box of a wide hull ends at its lower corner when the camera leans; the angle below the
    horizon must be that of the middle all the same.
    """
    up = np.array([0.0, math.sin(4 * DEG), math.cos(4 * DEG)])
    middle, half = vision.H / 2 + 30, 60
    level = vision.objects(
        [(0, 0.9, 320 - half, 150, 320 + half, middle)],
        "depan",
        (0, 0, 0),
        vertical=np.array([0.0, 0, 1]),
    )[0][0]
    corner = middle + 0.7 * half * math.tan(4 * DEG)
    leaning = vision.objects(
        [(0, 0.9, 320 - half, 150, 320 + half, corner)], "depan", (0, 0, 0), vertical=up
    )[0][0]
    assert leaning["depression"] == pytest.approx(level["depression"], abs=0.1 * DEG)


# Tracker

class Sea:
    """Boats and buoys as the cameras would show them: angles with the noise of the boxes, and
    water that goes up and down under each of them.
    """
    EYE = 0.99

    def __init__(self, seed=1, swell=0.10, strip=0.0):
        """strip: how much too low the water line is seen (px) when only a strip of a hull, less
        than 25 px wide, is in the picture.
        """
        self.g, self.swell, self.strip, self.water = np.random.default_rng(seed), swell, strip, {}

    def look(self, camera, things, t):
        """things: name -> (kind, x, y, heading, length, beam). Own vessel at the origin, heading
        east.
        """
        forward, out = vision.CAMERAS[camera][1], []
        for name, (kind, x, y, heading, length, beam) in things.items():
            phase = self.water.setdefault(name, self.g.uniform(0, 6.28))
            q = np.linspace(0, 2 * math.pi, 73)
            hull = (
                np.array([x, y])
                + np.stack([length / 2 * np.cos(q), beam / 2 * np.sin(q)], 1) @ np.array(
                    [
                        [math.cos(heading), math.sin(heading)],
                        [-math.sin(heading), math.cos(heading)],
                    ]
                )
            )
            az = np.array([wrap(math.atan2(b, a) - forward) for a, b in hull])
            lo, hi = az.min(), az.max()
            if hi < -vision.HALF_FOV or lo > vision.HALF_FOV or hi - lo > 3:
                continue
            cut_right, cut_left = lo < -vision.HALF_FOV, hi > vision.HALF_FOV
            lo = max(lo, -vision.HALF_FOV) + self.g.normal(0, 0.7) / vision.FOCAL
            hi = min(hi, vision.HALF_FOV) + self.g.normal(0, 0.7) / vision.FOCAL
            up = self.EYE - self.swell * math.sin(1.7 * t + phase)
            down = math.atan(up / np.hypot(*hull.T).min()) + self.g.normal(0, 1.0) / vision.FOCAL
            if (cut_left or cut_right) and (hi - lo) * vision.FOCAL < 25:
                down += self.strip / vision.FOCAL
            out.append(
                dict(
                    kind=kind,
                    score=0.8,
                    camera=camera,
                    azimuth=wrap(forward + (lo + hi) / 2),
                    depression=down,
                    half_width=(hi - lo) / 2,
                    cut_left=cut_left,
                    cut_right=cut_right,
                    bow_seen=False,
                    bow_offset=0.0,
                    box=[0, 0, 0, 0],
                )
            )
        return out

    def run(self, seconds, place, start=0.0, tracker=None):
        """Every camera five times a second, one after the other. place: t -> things."""
        tr = tracker or Tracker()
        tr.swell(self.swell / 1.4)
        for i in range(round(seconds * 25)):
            t = start + i / 25
            name = list(vision.CAMERAS)[i % 5]
            tr.camera(
                t, name, self.look(name, place(t), t), (0.0, 0.0, self.EYE),
                vision.CAMERAS[name][1],
            )
        return tr


@pytest.mark.parametrize("seed", range(6))
def test_tracker_follows_a_crossing_boat(seed):
    def at(t):
        return {"perahu": ("boat", 70 - 1.0 * t, 60 - 3.0 * t, math.atan2(-3, -1), 9.0, 2.7)}

    tr = Sea(seed).run(12, at)
    boats = tr.confirmed()
    assert len(boats) == 1 and boats[0].kind == "boat" and boats[0].moving
    b, (_, x, y, h, *_) = boats[0], at(12 - 1 / 25)["perahu"]
    assert np.hypot(b.x[0] - x, b.x[1] - y) < 0.2 * np.hypot(x, y)
    assert np.hypot(b.x[2] + 1, b.x[3] + 3) < 0.9 and abs(wrap(b.heading - h)) < 20 * DEG


@pytest.mark.parametrize("seed", range(4))
def test_growing_box_warns_even_when_the_water_line_says_nothing(seed):
    """A boat that comes straight at the vessel hardly moves in the picture. The growth of the box
    gives the time that is left, although the first guess is much too far.
    """
    tr = Sea(seed, swell=0.25).run(
        8, lambda t: {"perahu": ("boat", 90 - 4.0 * t, 0.0, math.pi, 9.0, 2.7)}
    )
    b = tr.confirmed()[0]
    assert b.x[0] / -b.x[2] == pytest.approx((90 - 32) / 4.0, rel=0.25)


def tug(t, speed=2.0, begin=8.0, turn=25 * DEG):
    """Comes from ahead and turns out at 8 degrees per second, so that its side comes into view."""
    dt = 0.05
    x, y, h = 95.0, 0.0, math.pi
    for i in range(round(t / dt)):
        h = math.pi - min(max(i * dt - begin, 0.0) * 8 * DEG, turn)
        x, y = x + speed * dt * math.cos(h), y + speed * dt * math.sin(h)
    return {"tunda": ("boat", x, y, h, 22.0, 7.5)}


def test_boat_that_turns_does_not_seem_to_come_faster():
    """The side of a turning boat grows in the picture just as if it came nearer fast. The filter
    must not fall for that.
    """
    fastest = []
    for seed in range(6):
        sea, tr = Sea(seed), None
        tr = sea.run(8, tug)
        speeds = []
        for k in range(12):
            tr = sea.run(0.5, tug, 8 + 0.5 * k, tr)
            speeds.append(max(-b.x[2] for b in tr.confirmed()))
        fastest.append(max(speeds))
    assert np.median(fastest) < 2.0 + 0.8 and max(fastest) < 2.0 + 1.5


def test_bow_in_the_picture_does_not_slow_a_boat_down():
    """Its direction is a few degrees out in every picture. That must not add up to a brake on the
    speed ahead.
    """
    tr, g = Tracker(), np.random.default_rng(1)
    b = Track(1, 0.0, "boat", [100.0, 0, -4.0, 1.5], np.diag([25.0, 25.0, 0.8 ** 2, 2.4 ** 2]))
    tr.tracks = [b]
    for _ in range(200):
        h = math.pi + g.normal(0, 25 * DEG)
        b.bow = 0.85 * b.bow + 0.45 * np.array([math.cos(h), math.sin(h)])
        b.keel()
    assert b.x[2] < -3.7 and b.p[2, 2] > 0.7 ** 2      # ahead: as before
    assert abs(b.x[3]) < 1.0 and b.p[3, 3] < 1.8 ** 2  # sideways: known better


@pytest.mark.parametrize("speed, want", [(0.55, 0), (-0.55, -94), (0.0, -94)])
def test_motion_tells_whether_a_boat_with_its_bow_to_the_right_comes_or_goes(speed, want):
    """The high stem of a jukung is found in the picture even from its quarter. Taken for a boat
    that comes, its heading would be 94 degrees out.
    """
    tr, az = Tracker(), 43 * DEG
    b = Track(1, 0.0, "boat", [20.0, 20.0, speed, 0.0], np.diag([1.0, 1.0, 0.24 ** 2, 0.24 ** 2]))
    o = dict(
        kind="boat", score=0.8, camera="depan", azimuth=az, depression=0.03, half_width=0.1,
        cut_left=False, cut_right=False, bow_seen=True, bow_offset=0.62, box=[0, 0, 0, 0],
    )
    for _ in range(12):
        tr._shape(b, o, az, 28.0)
    assert abs(wrap(math.atan2(b.bow[1], b.bow[0]) - want * DEG)) < 6 * DEG


# far away by its water line, a small one and a ship
@pytest.mark.parametrize(
    "kind, wide, down, want",
    [
        ("boat", 0.52, 14.0, 0),
        ("buoy", 0.5, 14.0, 0),  # 4 m off by its water line, and then 7 cm wide: a glint
        ("boat", 20.0, 5.0, 1),
        ("buoy", 2.8, 5.0, 1),  # 11 m off: 8 m wide, and 1.1 m wide
        ("boat", 0.52, 0.35, 1),
        ("boat", 14.0, 0.35, 1),
    ],
)
def test_glint_on_the_water_begins_no_track(kind, wide, down, want):
    tr = Tracker()
    tr.camera(
        0.0,
        "depan",
        [
            dict(
                kind=kind, score=0.8, camera="depan", azimuth=0.1, depression=down * DEG,
                half_width=wide * DEG, cut_left=False, cut_right=False, bow_seen=False,
                bow_offset=0.0, box=[0, 0, 0, 0],
            )
        ],
        (0.0, 0.0, 0.99),
        0.0,
    )
    assert len(tr.tracks) == want


def test_leg_of_a_platform_is_no_boat():
    leg, tug = (0, 0.62, 0.0, 0.0, 41.0, 354.0), (0, 0.9, 0.0, 0.0, 60.0, 215.0)
    assert vision.clean([leg], "kiri") == [] and len(vision.clean([tug], "kiri")) == 1


@pytest.mark.parametrize("seed", range(4))
def test_buoy_and_boat_behind_each_other_stay_two(seed):
    tr = Sea(seed).run(
        9,
        lambda t: {
            "perahu": ("boat", 95 - 4.5 * t, 0.7, math.pi, 9.0, 2.7),
            "pelampung": ("buoy", 38.0, -2.5, 0.0, 1.8, 1.8),
        },
    )
    kinds = sorted((q.kind, q.moving) for q in tr.confirmed())
    assert kinds == [("boat", True), ("buoy", False)]


@pytest.mark.parametrize("seed", range(4))
def test_hull_on_the_seam_of_two_cameras(seed):
    """Around 36 degrees each of two cameras sees one part of the hull. Joined, the width is right,
    and so are distance and length.
    """
    c, s = math.cos(36 * DEG), math.sin(36 * DEG)

    def at(t):
        return {
            "perahu": ("boat", 22 * c + (t - 5) * s, 22 * s - (t - 5) * c, -54 * DEG, 9.0, 2.7)
        }

    whole, joined, keep = [], Tracker._joined, Tracker.__dict__["_joined"]
    Tracker._joined = staticmethod(
        lambda tr, o, t: whole.append((o, joined(tr, o, t))) or whole[-1][1]
    )
    try:
        tr = Sea(seed).run(10, at)
    finally:
        Tracker._joined = keep
    both = [
        (o, j)
        for o, j in whole
        if o["cut_left"] != o["cut_right"] and not j["cut_left"] and not j["cut_right"]
    ]
    assert len(both) > 20 and np.median([j["half_width"] / o["half_width"] for o, j in both]) > 1.4
    assert len(tr.confirmed()) == 1
    b, (_, x, y, h, *_) = tr.confirmed()[0], at(10)["perahu"]
    assert (
        np.hypot(b.x[0] - x, b.x[1] - y) < 0.1 * np.hypot(x, y)
        and b.length == pytest.approx(9.0, rel=0.2)
        and abs(wrap(b.heading - h)) < 15 * DEG
    )


@pytest.mark.parametrize("seed", range(6))
def test_hull_that_stays_on_the_seam_is_one_track_from_the_start(seed):
    """A tug comes at a constant bearing of 108 degrees to port. No camera ever sees it whole, so
    each half used to begin a track of its own, and the two could fall under different rules.
    """
    c, s = math.cos(108 * DEG), math.sin(108 * DEG)

    def at(t):
        return {"tunda": ("boat", (95 - 2.2 * t) * c, (95 - 2.2 * t) * s, -20 * DEG, 14.0, 4.5)}

    sea, tr, error = Sea(seed), None, []
    for k in range(24):
        tr = sea.run(1, at, k, tr)
        assert len(tr.tracks) == 1
        error.append(np.hypot(*tr.tracks[0].x[:2]) / (95 - 2.2 * (k + 1)))
    b = tr.confirmed()[0]
    assert 0.8 < np.median(error) < 1.25 and np.hypot(b.x[2] + 2.2 * c, b.x[3] + 2.2 * s) < 0.7


@pytest.mark.parametrize("seed", range(4))
def test_strip_of_a_far_hull_does_not_pull_it_near(seed):
    """A tug far astern goes over the seam of the two cameras there. Only a strip of it is in the
    second picture at first, and YOLO sees the water line of a strip too low.
    """

    def at(t):
        return {"tunda": ("boat", -95 + 3.0 * t, -7.5 + 1.1 * t, 20 * DEG, 22.0, 7.5)}

    sea, ratio = Sea(seed, strip=6.0), []
    tr = sea.run(1, at)
    for k in range(18):
        tr = sea.run(0.5, at, 1 + 0.5 * k, tr)
        _, x, y, *_ = at(1.5 + 0.5 * k)["tunda"]
        ratio.append(min(np.hypot(*b.x[:2]) for b in tr.confirmed()) / np.hypot(x, y))
    assert len(tr.confirmed()) == 1 and min(ratio) > 0.75


@pytest.mark.parametrize("seed", range(4))
def test_turn_towards_us_is_noticed_soon(seed):
    """A boat that would have passed ahead turns 40 degrees towards us within 4 s. From the fourth
    to the eighth second its velocity must be known again.
    """
    t = np.arange(0, 30, 0.05)
    h = 80 * DEG + np.clip((t - 10) * 9 * DEG, 0, 40 * DEG)
    x, y = 10 + np.cumsum(3 * np.cos(h)) * 0.05, -62 + np.cumsum(3 * np.sin(h)) * 0.05

    def at(q):
        return {
            "perahu": (
                "boat", float(np.interp(q, t, x)), float(np.interp(q, t, y)),
                float(np.interp(q, t, h)), 9.0, 2.0,
            ),
        }

    sea, error = Sea(seed), []
    tr = sea.run(13, at)
    for k in range(13, 18):
        tr = sea.run(1, at, k, tr)
        b, course = tr.confirmed()[0], at(k + 1)["perahu"][3]
        error.append(np.hypot(b.x[2] - 3 * np.cos(course), b.x[3] - 3 * np.sin(course)))
    assert np.mean(error) < 1.0 and error[-1] < 0.6


def test_boat_under_way_stays_so_while_its_speed_is_uncertain():
    b = Track(1, 0.0, "boat", [30, 0, 0.7, 0], np.diag([1, 1, 0.04, 0.04]))
    b.judge()
    assert b.moving
    # less is known for a while, but nothing says that it has stopped
    b.p[2, 2] = b.p[3, 3] = 0.8 ** 2
    b.judge()
    assert b.moving
    b.x[2] = 0.2
    b.judge()
    assert not b.moving


def test_echo_near_a_moving_boat_moves_with_it():
    tr = Sea(5).run(10, lambda t: {"perahu": ("boat", 24.0 - 1.6 * t, 6.0, math.pi, 9.0, 2.7)})
    b = tr.confirmed()[0]
    hull = dict(x=5.0, y=5.0, center_x=6.0, center_y=5.2, width=2.0, range=7.1)
    alone = dict(x=-6.0, y=0.0, center_x=-6.3, center_y=0.0, width=0.8, range=6.0)
    tr.lidar(10.0, [hull, alone], (0.0, 0.0, 0.8))
    assert len(tr.echoes) == 2
    moving, still = sorted(tr.echoes, key=lambda e: -abs(e[4]))
    assert (
        moving[4] == pytest.approx(b.x[2], abs=0.3)
        and moving[4] < -1.0
        and still[4:] == (0.0, 0.0)
    )


# Rules

@pytest.mark.parametrize(
    "bearing, course, speed, want",
    [
        (2, 180, 2.0, colreg.HEAD_ON),
        (-15, 170, 2.0, colreg.HEAD_ON),
        (-45, 90, 2.0, colreg.GIVE_WAY),
        (-80, 100, 2.0, colreg.GIVE_WAY),
        (-30, 120, 2.0, colreg.GIVE_WAY),
        (45, -90, 2.0, colreg.STAND_ON),
        (80, -100, 2.0, colreg.STAND_ON),
        (0, 0, 0.7, colreg.OVERTAKING),
        (10, -20, 0.8, colreg.OVERTAKING),
        (180, 0, 3.0, colreg.OVERTAKEN),
        (-150, 20, 3.0, colreg.OVERTAKEN),
        (20, 90, 0.1, colreg.STILL),
    ],
)
def test_situation(bearing, course, speed, want):
    b = bearing * DEG
    assert (
        colreg.situation(
            (0, 0, 0.0, 1.5), (60 * math.cos(b), 60 * math.sin(b), course * DEG, speed)
        )
        == want
    )


def meet(x, y, vx, vy, role, **more):
    a, q = Avoidance(), Route([(300, 0)], start=(0, 0))
    ob = Obstacle(x, y, vx, vy, 11.5, 3.1, math.atan2(vy, vx), "boat", role, **more)
    return (*a.choose((0, 0, 0.0, 1.5), q, 1.5, [ob])[:2], a)


def test_head_on_turns_to_starboard():
    offset, throttle, _ = meet(70, 0, -2.0, 0, colreg.HEAD_ON)
    assert offset <= -30 * DEG + 1e-6 and throttle == 1.0  # large enough to be seen, Rule 8b


def test_gives_way_behind_the_other():
    offset, throttle, a = meet(45, -60, 0, 2.0, colreg.GIVE_WAY)
    assert offset < 0 or throttle < 1
    path = a.paths((0, 0, 0.0, 1.5), Route([(300, 0)], start=(0, 0)), 1.5)
    x, y, ts = path[0][a.best], path[1][a.best], path[3]
    k = np.nonzero(np.diff(np.sign(x - 45)))[0]
    # crosses the track of the other astern of it
    assert len(k) == 0 or y[k[0]] < -60 + 2.0 * ts[k[0]]


def test_stand_on_keeps_course():
    assert meet(45, 60, 0, -2.0, colreg.STAND_ON, trust=True)[:2] == (0.0, 1.0)
    offset, throttle, _ = meet(30, 38, 0, -2.0, colreg.STAND_ON, trust=False)
    assert offset <= 0 and (offset, throttle) != (0.0, 1.0)  # acts, and not to port: Rule 17c


def test_acts_only_when_it_is_apparent_that_the_other_does_not():
    """Rule 17a(ii): a rough estimate is not enough to leave the course, but time does not wait for
    a better one for ever.
    """

    def seconds(blur):
        """Until it acts; the other one comes from astern with 4.7 m/s."""
        e = colreg.Encounter()
        return next(
            t
            for t in range(30)
            if (
                e.update(
                    t, (1.5 * t, 0, 0.0, 1.5), (4.7 * t - 95, 0, 0.0, 4.7), 5, True, blur=blur
                )
                and not e.trust
            )
        )

    sure, rough = seconds((1.0, 0.1)), seconds((8.0, 1.0))
    # and still 15 s before the hulls would meet
    assert sure + 5 <= rough <= sure + 10 and (95 - 5 - 3.2 * rough) / 3.2 > 15


def test_boat_that_seemed_to_lie_still_is_trusted_like_any_other():
    """A slow boat from port is seen to move only after some seconds. Until then it counts as a
    thing to steer round, but that must not take away the time in which it can give way.
    """
    e, seen = (
        colreg.Encounter(),
        lambda t, v, settled: e.update(
            t, (1.5 * t, 0, 0, 1.5), (40 + 0.5 * t, 22 - 0.5 * t, -45 * DEG, v), 3.0, settled
        ),
    )
    for t in range(4):
        assert seen(t, 0.0, False) == colreg.STILL
    for t in range(4, 9):
        assert seen(t, 0.7, True) == colreg.STAND_ON and e.trust and not e.act


def test_vessel_from_ahead_stays_head_on_while_steering_back_to_the_line():
    """14 m beside its line Jaladhi steers back at 50 degrees. The rule comes from the leg,
    otherwise it would take the vessel ahead for one that crosses from port.
    """
    own, other = (57, 14, -50 * DEG, 1.5), (200, -6, -172 * DEG, 2.7)
    assert colreg.Encounter().update(0, own, other, 10, True, leg=0.0) == colreg.HEAD_ON
    assert colreg.Encounter().update(0, own, other, 10, True) == colreg.STAND_ON


def test_encounter_lasts_until_past_and_clear():
    e, own = colreg.Encounter(), (0, 0, 0.0, 1.5)
    assert e.update(0, own, (60, 0, math.pi, 2.0), 5, True) == colreg.HEAD_ON
    for t in range(1, 3):
        # no danger for a moment is not yet clear
        assert e.update(t, own, (60, 30, math.pi, 2.0), 5, True) == colreg.HEAD_ON
    for t in range(3, 9):
        last = e.update(t, own, (-20, 10, math.pi, 2.0), 5, True)
    assert last == colreg.FREE


def test_boat_that_shows_only_abeam_that_it_moves_is_being_overtaken():
    """Rule 13d: Jaladhi came up from astern. The boat makes 0.6 m/s, which is known only when
    Jaladhi is beside it; that does not make it a boat crossing from starboard.
    """
    e = colreg.Encounter()
    for t in range(42):
        role = e.update(
            t,
            (1.5 * t, 14, 0.0, 1.5),
            (40 + 0.6 * t, 0, 0.0, 0.6 if t >= 40 else 0.0),
            4,
            True,
            leg=0.0,
        )
    assert role == colreg.OVERTAKING
    # nothing known of how it came there
    assert (
        colreg.Encounter().update(0, (60, 14, 0.0, 1.5), (64, 0, 0.0, 0.6), 4, True, leg=0.0)
        == colreg.GIVE_WAY
    )


@pytest.mark.parametrize("y", [-40, -48, -55])
def test_does_not_come_back_close_to_a_slow_vessel(y):
    """A slow vessel still sails beside Jaladhi after an evasion. The way back to the line would
    pass 14 m from its middle, also at half speed.
    """
    a, c = Avoidance(), -44 * DEG
    a.last = (-30 * DEG, 1.0)
    o = Obstacle(
        159 + 22 * math.cos(60 * DEG), y + 22 * math.sin(60 * DEG), 1.2 * math.cos(c),
        1.2 * math.sin(c), 7, 3.7, c, role=colreg.STAND_ON, sigma=0.8, sigma_v=0.12,
    )
    offset, _, _, path, _ = a.choose(
        (159, y, -30 * DEG, 1.5), Route([(210, 0)], start=(0, 0)), 1.5, [o], 0.0
    )
    t = 0.5 * np.arange(1, len(path) + 1)
    assert (
        offset < 0
        and np.hypot(path[:, 0] - o.x - o.vx * t, path[:, 1] - o.y - o.vy * t).min() > 18
    )


def test_nothing_around_nothing_done():
    n = Navigator()
    n.odometry(0.0, dict(x=0, y=0, z=0, roll=0, pitch=0, yaw=0, vx=1.5, vy=0, vz=0, p=0, q=0, r=0))
    assert n.step(0.0) is None and not n.send([])
    assert n.send([(100, 0)])
    rate, speed, side = n.step(0.1)
    assert abs(rate) < 1e-6 and speed == pytest.approx(1.5) and side == 0


def voyage(n, points, start, limit, place=None):
    """Sends a route from start and sails it without waves or sensor errors, from another place if
    one is given: x, y, heading. Returns the track.
    """

    def here(x, y, yaw, v):
        return dict(
            x=x, y=y, z=0, roll=0, pitch=0, yaw=yaw, vx=v * math.cos(yaw), vy=v * math.sin(yaw),
            vz=0, p=0, q=0, r=0,
        )

    n.odometry(0.0, here(*start, 0.0))
    n.send(points)
    (x, y, yaw), v, rate, track = place or start, 1.0, 0.0, []
    for i in range(1, int(limit / 0.1)):
        n.odometry(0.1 * i, here(x, y, yaw, v))
        want = n.step(0.1 * i)
        if want is None:
            break
        rate, v = rate + 0.15 * (want[0] - rate), v + 0.05 * (want[1] - v)
        yaw = wrap(yaw + 0.1 * rate)
        x, y = x + 0.1 * v * math.cos(yaw), y + 0.1 * v * math.sin(yaw)
        track.append((x, y))
    return np.array(track)


def nearest(track, point):
    return float(np.hypot(*(track - point).T).min())


@pytest.mark.parametrize("seed", range(4))
def test_overtakes_a_slow_boat_in_one_go(seed):
    """Out to the side, on beside the line until it is past, and back: not following the boat at
    half speed, and not farther and farther away from the line.
    """
    g, n = np.random.default_rng(seed), Navigator()

    def boat(t):
        v, c = 0.7 + g.normal(0, 0.1), g.normal(0, 0.15)
        return [
            Obstacle(
                45 + 0.7 * t + g.normal(0, 1), 0.5 + g.normal(0, 0.5), v * math.cos(c),
                v * math.sin(c), 7, 2.1, c, role=colreg.OVERTAKING, sigma=1.3, sigma_v=0.22,
            )
        ]

    n._obstacles = boat
    track = voyage(n, [(220, 0)], (0, 0, 0.0), 400)
    x = np.interp(np.arange(len(track)) * 0.1, [0, 400], [45, 45 + 0.7 * 400])
    # 147 s without the boat
    assert n.route.done and len(track) / 10 < 165 and np.abs(track[:, 1]).max() < 27
    assert np.hypot(track[:, 0] - x, track[:, 1] - 0.5).min() > 14


@pytest.mark.parametrize("speed", [-0.3, -0.8])
def test_prediction_knows_when_the_vessel_goes_astern(speed):
    """Going astern the motion points away from the bow. The prediction has to begin backwards and
    then go ahead on the line, without a turn.
    """
    n = Navigator()
    here = dict(
        x=20.0, y=0.0, z=0, roll=0, pitch=0, yaw=0.0, vx=speed, vy=0.0, vz=0, p=0, q=0, r=0
    )
    n.odometry(0.0, dict(here, x=0.0))
    n.send([(100, 0)])
    n.odometry(0.1, here)
    n.plan(0.1)
    x, y = n.predicted.T
    assert (
        x[0] == pytest.approx(20 + 0.5 * (0.75 * speed + 0.25 * 1.5), abs=0.01)
        and np.abs(y[x < 97]).max() < 0.1
        and x[-1] == pytest.approx(100, abs=3)
    )


def test_waypoint_counts_only_when_passed_close_by():
    r = Route([(100, 0), (100, 30), (0, 30)], start=(0, 0))
    for x in range(0, 130):  # goes by 20 m beside it, and only then comes onto the line
        r.update(x, -20)
    for y in range(-20, 1):
        r.update(130, y)
    assert r.leg == 0
    assert r.bearing(130, 0) == pytest.approx(math.pi) and r.bearing(50, 0) == pytest.approx(0)
    r.update(101, 0.5)
    assert r.leg == 1


def test_comes_back_to_a_waypoint_it_had_to_leave_aside():
    n = Navigator()
    track = voyage(n, [(150, 25), (0, 25)], (150, 0, 90 * DEG), 300, place=(165, 80, 60 * DEG))
    assert n.route.done and nearest(track, (150, 25)) < 1.6 and nearest(track, (0, 25)) < 1.6
    assert len(track) / 10 < 1.3 * (57 + 150) / 1.5


def test_thing_on_the_next_leg_does_not_spoil_the_waypoint():
    n = Navigator(chart=[dict(x=21, y=-16, radius=1.0)])
    points = [(0, 0), (0, -22), (95, -22)]
    track = voyage(n, points, (95, 0, math.pi), 400)
    assert n.route.done and max(nearest(track, q) for q in points) < 3.6
    assert nearest(track, (21, -16)) > 9.0  # wanted: 10 m free, and the thing has a radius of 1 m
    assert len(track) / 10 < 1.3 * (95 + 22 + 95) / 1.5


def test_counts_how_often_it_went_past_a_waypoint():
    r = Route([(100, 0), (200, 0)], start=(0, 0))
    for x in (50, 98, 99.9, 100.1, 99.9, 100.1, 102):  # stays beside it for a while
        r.update(x, 9)
    assert r.missed == 0
    r.update(104, 9)
    assert (r.leg, r.missed) == (0, 1)
    # on the way back it does not get there either
    r.update(140, 9)
    r.update(96, 9)
    r.update(90, 9)
    assert r.missed == 2
    r.update(100, 1)
    assert (r.leg, r.missed) == (1, 0)


def still(x, y):
    return lambda t: [Obstacle(x, y, 0, 0, 7, 2.1, 0.0, role=colreg.STILL, sigma=1.5)]


def circling(t):
    a = 0.7 * t / 4
    return [
        Obstacle(
            100 + 4 * math.cos(a), 4 * math.sin(a), -0.7 * math.sin(a), 0.7 * math.cos(a), 7, 2.1,
            a + math.pi / 2, role=colreg.FREE, sigma=1.0, sigma_v=0.2,
        )
    ]


@pytest.mark.parametrize(
    "things, points, limit, reached, note",
    [
        # used to go round it for ever
        (still(100, 0), [(100, 0)], 120, False, "waypoint 1 dilewati: ada benda diam di situ"),
        (
            still(100, 0),
            [(100, 0), (100, 60)],
            120,
            False,
            "waypoint 1 dilewati: ada benda diam di situ",
        ),
        # there is room beside it, and after a miss the vessel turns round soon
        (still(93, -7), [(100, 0)], 140, True, None),
        (circling, [(100, 0)], 330, False, "waypoint 1 dilewati: 3 kali terhalang"),
    ],
)
def test_route_ends_although_something_lies_on_a_waypoint(things, points, limit, reached, note):
    n = Navigator()
    n._obstacles = things
    track = voyage(n, points, (0, 0, 0.0), limit)
    assert n.route.done and not n.active and (nearest(track, (100, 0)) < 3.6) == reached
    assert n.notes == ([note] if note else []) and n.skipped == ([(100, 0)] if note else [])
    assert n.situation == (
        "rute selesai, 1 waypoint dilewati karena terhalang" if note else "rute selesai"
    )
    assert n.send([(0, 0)]) and n.skipped == []


def test_without_avoidance_no_waypoint_is_left_out():
    n = Navigator()
    n.enabled, n._obstacles = False, still(100, 0)
    assert nearest(voyage(n, [(100, 0)], (0, 0, 0.0), 120), (100, 0)) < 1.6 and n.skipped == []
