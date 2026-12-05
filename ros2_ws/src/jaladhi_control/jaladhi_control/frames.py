"""Angles and the local frame: x east, y north, origin 7.65 S 113.25 E (Madura Strait, 3 km north
of Gili Ketapang).
"""

import math

import numpy as np

LAT0, LON0 = -7.65, 113.25
_a, _f = 6378137.0, 1 / 298.257223563
_e2 = _f * (2 - _f)
_w = math.sqrt(1 - _e2 * math.sin(math.radians(LAT0)) ** 2)
NORTH, EAST = _a * (1 - _e2) / _w ** 3, _a / _w * math.cos(math.radians(LAT0))  # m per radian


def to_local(lat, lon):
    return math.radians(lon - LON0) * EAST, math.radians(lat - LAT0) * NORTH


def to_geodetic(x, y):
    return LAT0 + math.degrees(y / NORTH), LON0 + math.degrees(x / EAST)


def wrap(a):
    """Angle between -pi and pi; works on arrays too."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def compass(yaw):
    """Yaw (rad, counterclockwise from east) -> compass heading (degrees, clockwise from north)."""
    return (90.0 - math.degrees(yaw)) % 360.0


def rotation(roll, pitch, yaw):
    """Vessel axes (x forward, y port, z up) -> local axes."""
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quaternion(roll, pitch, yaw):
    """w x y z"""
    cr = math.cos(roll / 2)
    sr = math.sin(roll / 2)
    cp = math.cos(pitch / 2)
    sp = math.sin(pitch / 2)
    cy = math.cos(yaw / 2)
    sy = math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )
