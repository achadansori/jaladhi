"""Runs the physics of the Gazebo plugin without Gazebo: the C++ core through ctypes."""

import ctypes
import pathlib
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
PKG = HERE.parent / "ros2_ws" / "src" / "jaladhi_gazebo"
sys.path.insert(0, str(PKG / "scripts"))
import sea_state  # noqa: E402,F401

OUT = (
    "x y z qw qx qy qz vx vy vz p q r ax ay az u volt soc wet t1 t2 t3 t4 i1 i2 i3 i4 d1 d2 d3 d4 "
    "t _"
).split()
C = {k: i for i, k in enumerate(OUT)}


def library():
    src, inc, lib = PKG / "src" / "capi.cpp", PKG / "include", HERE / "build" / "libjaladhi.so"
    if not lib.exists() or lib.stat().st_mtime < max(
        q.stat().st_mtime for q in (src, *(inc / "jaladhi").glob("*.hpp"))
    ):
        lib.parent.mkdir(exist_ok=True)
        subprocess.run(
            [
                "g++", "-std=c++17", "-O3", "-shared", "-fPIC", "-I", inc, "-I",
                "/usr/include/eigen3", src, "-o", lib,
            ],
            check=True,
        )
    q = ctypes.CDLL(str(lib))
    q.jal_new.restype = q.jal_traffic.restype = ctypes.c_void_p
    return q


LIB = library()


def _p(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


class Vessel:
    """One vessel in one sea."""

    def __init__(self, data=PKG / "data"):
        self.h = ctypes.c_void_p(LIB.jal_new(str(data).encode()))
        if not self.h:
            raise RuntimeError("the vessel data could not be read")
        self.t, self.out = 0.0, np.zeros(34)
        self.draught = dict(
            line.strip().split(",")
            for line in open(data / "vessel.csv")
            if not line.startswith("#")
        )["draught"]
        self.draught = float(self.draught)
        self.place()

    def __del__(self):
        if getattr(self, "h", None):
            LIB.jal_free(self.h)

    def sea(self, waves=np.zeros((0, 4)), current=(0, 0), wind=(0, 0), gust=0.12):
        w = np.ascontiguousarray(waves, float)
        LIB.jal_sea(
            self.h, len(w), _p(w), _p(np.array(current, float)), _p(np.array(wind, float)),
            ctypes.c_double(gust),
        )

    def place(self, x=0.0, y=0.0, yaw=0.0, speed=0.0, roll=0.0, pitch=0.0, dz=0.0, t=0.0):
        cr = np.cos(roll / 2)
        sr = np.sin(roll / 2)
        cp = np.cos(pitch / 2)
        sp = np.sin(pitch / 2)
        cy = np.cos(yaw / 2)
        sy = np.sin(yaw / 2)
        q = [
            cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
        s = np.array(
            [x, y, -self.draught + dz, *q, speed * np.cos(yaw), speed * np.sin(yaw), 0, 0, 0, 0]
        )
        self.t = t
        LIB.jal_set(self.h, ctypes.c_double(t), _p(s))
        self.out[:13] = s

    def tune(self, what, value):
        LIB.jal_tune(
            self.h,
            {"dragSway": 0, "advanceLimit": 1, "dragHeave": 2, "mass": 3, "cg_z": 4}[what],
            ctypes.c_double(value),
        )

    def soc(self, value):
        LIB.jal_soc(self.h, ctypes.c_double(value))

    def run(self, pwm, seconds, dt=0.004):
        n = max(1, round(seconds / dt))
        LIB.jal_run(self.h, ctypes.c_double(dt), n, _p(np.asarray(pwm, float)), _p(self.out))
        self.t += n * dt
        return self.out

    def eta(self, xy, t=None):
        xy = np.ascontiguousarray(xy, float).reshape(-1, 2)
        out = np.zeros(len(xy))
        LIB.jal_eta(self.h, ctypes.c_double(self.t if t is None else t), len(xy), _p(xy), _p(out))
        return out

    @property
    def euler(self):
        w, x, y, z = self.out[3:7]
        return (
            np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
            np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
        )


# Omni-X mixing, the same as in jaladhi_control/mixing.py
SURGE, SWAY, YAW = np.array([1, 1, 1, 1.0]), np.array([-1, 1, 1, -1.0]), np.array([-1, 1, -1, 1.0])


def mix(surge, sway, yaw):
    """Demands from -1 to 1 -> PWM in microseconds, scaled down together when a motor would go over
    its limit.
    """
    m = surge * SURGE + sway * SWAY + yaw * YAW
    m = m / max(1.0, np.abs(m).max())
    return 1500 + 400 * m
