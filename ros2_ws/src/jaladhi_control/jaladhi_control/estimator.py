"""Attitude, position and speed from IMU, GNSS and compass with an error-state Kalman filter, a
small version of what the EKF of ArduPilot does.

The gyros and accelerometers carry the motion between two GNSS fixes. Because the filter knows the
speed from GNSS, it can tell a tilt from an acceleration, and in waves even part of the compass
error shows. State: position, speed, attitude, gyro bias and the constant part of the compass
error.
"""

import math

import numpy as np

G = np.array([0.0, 0.0, 9.81])
P, V, A, B, M = slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12), 12
# noise densities, wider than the MPU6000 alone to cover its bias and mounting (k)
ACC, GYRO, WALK = 0.012 ** 2, 3e-4 ** 2, 1e-5 ** 2
FIX, SPEED, COMPASS = 0.04, 0.06, math.radians(0.8)  # m, m/s, rad for one reading


def cross(a):
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])


def turn(v):
    """Rotation matrix of a rotation vector."""
    a = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if a < 1e-9:
        return np.eye(3) + cross(v)
    k = cross(v / a)
    return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k


class Estimator:
    def __init__(self, antenna, imu):
        """Places of the GNSS antenna and the IMU in vessel axes m."""
        self.imu = np.asarray(imu, float)
        self.arm = np.asarray(antenna, float) - np.asarray(imu, float)
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.r = np.eye(3)
        self.bias = np.zeros(3)
        self.compass_error = 0.0
        self.rate = np.zeros(3)
        self.first, self.yaw, self.ready = [], None, False
        self.c = np.diag(
            [0.1 ** 2] * 3 + [0.2 ** 2] * 3 + [math.radians(3) ** 2] * 3
            + [math.radians(0.1) ** 2] * 3 + [math.radians(1.7) ** 2]
        )

    def predict(self, dt, gyro, acc):
        if not self.ready:
            self.first = (self.first + [acc])[-50:]
            self.rate = gyro
            return
        self.rate = gyro - self.bias
        f = self.r @ acc
        self.p = self.p + self.v * dt
        self.v = self.v + (f - G) * dt
        self.r = self.r @ turn(self.rate * dt)
        s = np.eye(13)
        s[P, V] = np.eye(3) * dt
        s[V, A] = -cross(f) * dt
        s[A, B] = -self.r * dt
        self.c = s @ self.c @ s.T
        i = np.arange(3)
        self.c[3 + i, 3 + i] += ACC * dt
        self.c[6 + i, 6 + i] += GYRO * dt
        self.c[9 + i, 9 + i] += WALK * dt

    def _correct(self, e, h, noise):
        k = np.linalg.solve(h @ self.c @ h.T + np.diag(noise), h @ self.c).T
        d = k @ e
        self.c = (np.eye(13) - k @ h) @ self.c
        self.c = (self.c + self.c.T) / 2
        self.p = self.p + d[P]
        self.v = self.v + d[V]
        self.bias = self.bias + d[B]
        self.compass_error = self.compass_error + d[M]
        self.r = turn(d[A]) @ self.r
        u, _, w = np.linalg.svd(self.r)
        self.r = u @ w

    def gnss(self, place, speed):
        """Antenna: place (m, local) and speed (m/s)."""
        place, speed = np.asarray(place, float), np.asarray(speed, float)
        if not self.ready:
            if self.yaw is not None and len(self.first) >= 25:
                up = np.mean(self.first, 0)
                up /= np.linalg.norm(up)
                pitch, roll = math.asin(-up[0]), math.atan2(up[1], up[2])
                cy, sy = math.cos(self.yaw), math.sin(self.yaw)
                self.r = (
                    np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
                    @ turn(np.array([0, pitch, 0])) @ turn(np.array([roll, 0, 0]))
                )
                self.p = place - self.r @ self.arm
                self.v = speed - self.r @ np.cross(self.rate, self.arm)
                self.ready = True
            return
        a, b = self.r @ self.arm, self.r @ np.cross(self.rate, self.arm)
        h = np.zeros((6, 13))
        h[P, P], h[P, A], h[V, V], h[V, A] = np.eye(3), -cross(a), np.eye(3), -cross(b)
        self._correct(
            np.concatenate([place - self.p - a, speed - self.v - b]),
            h,
            [FIX ** 2, FIX ** 2, (2 * FIX) ** 2] + [SPEED ** 2] * 3,
        )

    def compass(self, yaw):
        if not self.ready:
            self.yaw = yaw
            return
        h = np.zeros((1, 13))
        h[0, 8], h[0, M] = 1.0, 1.0
        e = (
            (yaw - math.atan2(self.r[1, 0], self.r[0, 0]) - self.compass_error + math.pi)
            % (2 * math.pi)
            - math.pi
        )
        self._correct(np.array([e]), h, [COMPASS ** 2])

    def origin(self):
        """Place and speed of the vessel origin (midship, water line)."""
        return self.p - self.r @ self.imu, self.v - self.r @ np.cross(self.rate, self.imu)
