"""Signals as the real devices give them. Gazebo delivers exact values; these models add what the
datasheets (and Table II of the paper) say.

On the real vessel sim_devices_node, which uses this file, is replaced by the drivers of the
devices; all other nodes stay the same. Values marked (k) are estimates, see docs/hardware.md.
"""

import math

import numpy as np

from .lidar import TRUE, WATER


class RplidarA2M12:
    """16 kHz, 10 turns per second, 0.225 degrees. Error over water from Table II of the paper,
    scatter from the Slamtec accuracy (1 % to 3 m, 2 % to 5 m, 2.5 % beyond, taken as two standard
    deviations); some points are missing, more of them beyond 10 m, where dark surfaces are out of
    range (k).
    """

    def __init__(self, seed=1):
        self.rng = np.random.default_rng(seed)

    def __call__(self, ideal):
        r = np.asarray(ideal, float)
        out = np.full(len(r), np.inf)
        ok = np.isfinite(r) & (r >= 0.2) & (r <= 12.0)
        q = r[ok]
        percent = np.where(q <= 3, 0.01, np.where(q <= 5, 0.02, 0.025))
        shown = np.interp(q, TRUE, WATER) * (1 + self.rng.standard_normal(len(q)) * percent / 2)
        lost = self.rng.random(len(q)) < np.where(q > 10, 0.5, 0.03)
        out[ok] = np.where(lost, np.inf, np.round(shown, 3))
        return out


class Here3:
    """u-blox M8P-2, 8 Hz: 0.025 m horizontally with RTK; height 1.5 times worse (k), speed 0.05
    m/s. The error wanders slowly instead of jumping.
    """

    def __init__(self, seed=2, rtk=True):
        self.rng = np.random.default_rng(seed)
        self.sigma = 0.025 if rtk else 1.5
        self.slow = self.rng.standard_normal(3) * self.sigma * 0.7

    def __call__(self, position, velocity):
        self.slow = 0.98 * self.slow + 0.2 * 0.7 * self.sigma * self.rng.standard_normal(3)
        scale = np.array([1, 1, 1.5])
        return (
            np.asarray(position, float) + scale * (
                self.slow + 0.5 * self.sigma * self.rng.standard_normal(3)
            ),
            np.asarray(velocity, float) + 0.05 * self.rng.standard_normal(3),
        )


class Compass:
    """ICM20948 in the HERE3: left-over error after calibration 1.5 degrees, scatter 0.6 degrees
    (k).
    """

    def __init__(self, seed=3):
        self.rng = np.random.default_rng(seed)
        self.error = math.radians(1.5) * float(np.clip(self.rng.standard_normal(), -1.5, 1.5))

    def __call__(self, yaw):
        return yaw + self.error + math.radians(0.6) * self.rng.standard_normal()


class Mpu6000:
    """Noise at 50 Hz and a small bias that is left after the start (k)."""

    def __init__(self, seed=4):
        self.rng = np.random.default_rng(seed)
        self.gyro, self.acc = (
            self.rng.standard_normal(3) * math.radians(0.05), self.rng.standard_normal(3) * 0.03
        )

    def __call__(self, rates, force, noisy=False):
        """noisy: the values already carry the noise (Gazebo adds it itself)."""
        a = 0.0 if noisy else 1.0
        return (
            np.asarray(rates) + self.gyro + a * 0.0006 * self.rng.standard_normal(3),
            np.asarray(force) + self.acc + a * 0.028 * self.rng.standard_normal(3),
        )


class WindSensors:
    """Renke RS-FSJT-N01: plus or minus (0.2 + 0.03 v) m/s, steps of 0.1 m/s, starts to turn at 0.5
    m/s. RS-FXJT-N01: eight directions, so steps of 45 degrees; vane flutter 5 degrees (k).
    """

    def __init__(self, seed=5):
        self.rng = np.random.default_rng(seed)

    def __call__(self, speed, direction):
        v = speed + self.rng.standard_normal() * (0.2 + 0.03 * speed) / 2
        return (
            max(0.0, round(v, 1)) if speed > 0.5 else 0.0,
            45 * round((direction + 5 * self.rng.standard_normal()) / 45) % 360,
        )


class Ping2:
    """Blue Robotics Ping2: 0.3 to 100 m, 0.5 % of the distance."""

    def __init__(self, seed=6):
        self.rng = np.random.default_rng(seed)

    def __call__(self, distance, confidence):
        if not 0.3 <= distance <= 100:
            return float("nan"), 0.0
        step = 0.005 * distance
        return round((distance + self.rng.standard_normal() * step / 2) / step) * step, confidence


class PowerSense:
    """Blue Robotics PSM read by the 12 bit converter of the Pixhawk (3.3 V): 11.0 V/V and 37.8788
    A/V with 0.330 V at no current.
    """

    def __call__(self, volt, ampere):
        step = 3.3 / 4096
        a, b = round(volt / 11.0 / step) * step, round((ampere / 37.8788 + 0.330) / step) * step
        return a * 11.0, max(0.0, (b - 0.330) * 37.8788)
