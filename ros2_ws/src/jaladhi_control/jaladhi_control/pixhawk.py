"""What the Pixhawk 2.4.8 does on Jaladhi: attitude and position, modes and arming, turn rate and
speed control, and the mixing for the four thrusters.

This is an emulation written for the simulation, not ArduPilot. The interface is the one of the
paper: ten PWM channels from the radio (receiver FS-iA10B) or from the Jetson (RC override). The
sticks of the radio count in MANUAL, the override in GUIDED. The switches of the radio always
count, so a person can take over at any time.

Channel     1100 us           1900 us              in MANUAL
1           30 deg/s to port  30 deg/s to starb.   yaw thrust
3           -2.2 m/s          2.2 m/s              forward thrust
4           0.5 m/s to port   0.5 m/s to starb.    sideways thrust
5           mode: below 1300 MANUAL, 1300 to 1700 HOLD, above 1700 GUIDED
7           arming: above 1700 armed, below 1300 disarmed
"""

import math

import numpy as np

from .estimator import Estimator
from .frames import to_local, wrap

RATE, SPEED, SIDE = math.radians(30), 2.2, 0.5  # full stick
STOP = np.full(4, 1500.0)
# omni-X: thrusters 1 bow port, 2 bow starboard, 3 stern port, 4 stern starboard, all at 45
# degrees; port and counterclockwise are positive
SURGE, SWAY, YAW = np.array([1, 1, 1, 1.0]), np.array([-1, 1, 1, -1.0]), np.array([-1, 1, -1, 1.0])
# steady speed against thrust demand in calm water, from the design study (analysis/)
THRUST = np.array([-1.0, -0.5, 0, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 1.0])
REACHED = np.array([-1.7, -1.01, 0, 0.633, 0.893, 1.102, 1.321, 1.514, 1.677, 1.853, 2.167])


def mix(surge, sway, yaw):
    """Demands from -1 to 1 -> PWM. Turning goes first: when a motor would pass its limit, forward
    and sideways thrust give way.
    """
    turn = np.clip(yaw, -0.6, 0.6) * YAW
    move = surge * SURGE + sway * SWAY
    room = 1.0 - np.abs(turn).max()
    m = move * min(1.0, room / max(np.abs(move).max(), 1e-9)) + turn
    return 1500 + 400 * m


def channels(rate=0.0, speed=0.0, side=0.0, mode=None, arm=None):
    """Turn rate (rad/s, port positive), speed and sideways speed (m/s, port positive) -> ten RC
    channels.
    """
    c = [0] * 10
    c[0] = round(1500 - 400 * max(-1, min(1, rate / RATE)))
    c[2] = round(1500 + 400 * max(-1, min(1, speed / SPEED)))
    c[3] = round(1500 - 400 * max(-1, min(1, side / SIDE)))
    c[4] = {None: 0, "MANUAL": 1100, "HOLD": 1500, "GUIDED": 1900}[mode]
    c[6] = 0 if arm is None else (1900 if arm else 1100)
    return c


class Pixhawk:
    def __init__(self, antenna=(-0.6885, 0.0, 0.900), imu=(-0.325, 0.0, 0.391), low_battery=13.2):
        """Places of HERE3 and of the Pixhawk from the vessel origin (midship, water line) m."""
        self.antenna = np.array(antenna)
        self.estimate = Estimator(antenna, imu)
        self.low_battery = low_battery
        self.r, self.p, self.v, self.rate = np.eye(3), np.zeros(3), np.zeros(3), np.zeros(3)
        self.t = None
        self.mode, self.armed, self.note = "MANUAL", False, ""
        self.since = None  # start of the present mode with the motors on
        self.rc, self.rc_time = [1500] * 10, -1e9  # from the Jetson
        self.stick, self.stick_time = [1500] * 10, -1e9  # from the radio
        self.switch = [None, None]
        self.i_rate = self.i_speed = 0.0
        self.anchor = None
        self.i_hold = np.zeros(2)
        self.pwm = STOP.copy()

    # Estimate

    @property
    def ready(self):
        return self.estimate.ready

    @property
    def euler(self):
        r = self.r
        return (
            math.atan2(r[2, 1], r[2, 2]),
            -math.asin(max(-1, min(1, r[2, 0]))),
            math.atan2(r[1, 0], r[0, 0]),
        )

    def imu(self, t, gyro, acc):
        """MPU6000 at 50 Hz."""
        if self.t is not None and t > self.t:
            self.estimate.predict(
                min(t - self.t, 0.1), np.asarray(gyro, float), np.asarray(acc, float)
            )
            self.r, self.rate = self.estimate.r, self.estimate.rate
            self.p, self.v = self.estimate.origin()
        self.t = t

    def compass(self, yaw):
        """Magnetometer of the HERE3, yaw in rad counterclockwise from east."""
        self.estimate.compass(yaw)

    def gnss(self, lat, lon, height, velocity):
        """HERE3 with RTK, 8 Hz. height: above mean sea level; velocity: east, north, up."""
        self.estimate.gnss((*to_local(lat, lon), height), velocity)

    # Modes

    def set_mode(self, mode):
        if mode not in ("MANUAL", "GUIDED", "HOLD"):
            return False, f"unknown mode {mode}"
        if mode != "MANUAL" and not self.ready:
            return False, "position or compass not ready yet"
        if mode != self.mode:
            self.mode, self.anchor, self.since, self.note = mode, None, None, ""
            self.i_rate = self.i_speed = 0.0
        return True, mode

    def arm(self, on, volt=None):
        if on and not self.ready:
            return False, "position or compass not ready yet"
        if on and volt is not None and volt < self.low_battery:
            return False, f"battery too low: {volt:.1f} V"
        self.armed = bool(on)
        return True, "arm" if on else "disarm"

    @staticmethod
    def _switches(channels):
        mode = (
            None
            if not channels[4]
            else "MANUAL"
            if channels[4] < 1300
            else "GUIDED"
            if channels[4] > 1700
            else "HOLD"
        )
        return mode, None if not channels[6] or 1300 <= channels[6] <= 1700 else channels[6] > 1700

    def override(self, t, channels):
        """From the Jetson. 0 leaves a channel as it is."""
        self.rc = [c if c else old for c, old in zip(channels, self.rc)]
        self.rc_time = t
        mode, on = self._switches(channels)
        if mode and mode != self.mode:
            self.set_mode(mode)
        if on is not None and on != self.armed:
            self.arm(on)

    def radio(self, t, channels):
        """From the receiver. A switch counts at the moment it is moved."""
        self.stick, self.stick_time = [c or 1500 for c in channels], t
        mode, on = self._switches(channels)
        if mode and mode != self.switch[0]:
            self.set_mode(mode)
        if on is not None and on != self.switch[1]:
            self.arm(on)
        self.switch = [mode, on]

    # Control

    def control(self, t, dt, volt=None):
        """PWM for the four ESCs, 50 times a second."""
        if not self.armed:
            self.pwm, self.since = STOP.copy(), None
            return self.pwm
        if self.since is None:
            self.since = t
        manual = self.mode == "MANUAL"
        stick = [(c - 1500) / 400 for c in (self.stick if manual else self.rc)]
        lost = t - max(self.stick_time if manual else self.rc_time, self.since) > 1.0
        if self.mode == "GUIDED" and lost:
            self.set_mode("HOLD")
            self.note = "no command from the Jetson for more than 1 s, holding position"
        if volt is not None and volt < 12.0:
            self.arm(False)
            self.note = f"battery below the limit: {volt:.1f} V, motors off"
            self.pwm = STOP.copy()
            return self.pwm
        if manual:
            self.pwm = STOP.copy() if lost else mix(stick[2], -stick[3], -stick[0])
        elif self.mode == "GUIDED" and any(stick[k] for k in (0, 2, 3)):
            self.anchor = None
            self.pwm = self._follow(-stick[0] * RATE, stick[2] * SPEED, -stick[3] * SIDE, dt)
        else:  # HOLD, or GUIDED with all sticks in the middle: no route
            self.pwm = self._hold(dt)
        return self.pwm

    def _follow(self, rate, speed, side, dt):
        yaw = self.euler[2]
        u = self.v[0] * math.cos(yaw) + self.v[1] * math.sin(yaw)
        e = rate - self.rate[2]
        self.i_rate = float(np.clip(self.i_rate + 0.35 * e * dt, -0.25, 0.25))
        n = 0.75 * rate + 0.35 * e + self.i_rate
        e = speed - u
        self.i_speed = float(np.clip(self.i_speed + 0.15 * e * dt, -0.35, 0.35))
        s = float(np.interp(speed, REACHED, THRUST)) + 0.35 * e + self.i_speed
        return mix(float(np.clip(s, -1, 1)), side / SIDE * 0.7, n)

    def _hold(self, dt):
        """Stays on the spot: the omni-X thrusters can push in every direction."""
        yaw = self.euler[2]
        if self.anchor is None:
            self.anchor = (self.p[0], self.p[1], yaw)
            self.i_hold = np.zeros(2)
        x, y, heading = self.anchor
        c, s = math.cos(yaw), math.sin(yaw)
        back = np.array([[c, s], [-s, c]])
        d, v = back @ np.array([x - self.p[0], y - self.p[1]]), back @ self.v[:2]
        d = d * min(1.0, 4.0 / max(np.linalg.norm(d), 1e-9))
        self.i_hold = np.clip(self.i_hold + 0.03 * d * dt, -0.6, 0.6)
        q = 0.22 * d - 0.45 * v + self.i_hold
        n = 0.8 * wrap(heading - yaw) - 0.5 * self.rate[2]
        return mix(
            float(np.clip(q[0], -1, 1)), float(np.clip(q[1], -1, 1)), float(np.clip(n, -0.5, 0.5))
        )

    def state(self):
        roll, pitch, yaw = self.euler
        return dict(
            x=float(self.p[0]), y=float(self.p[1]), z=float(self.p[2]), roll=roll, pitch=pitch,
            yaw=yaw, vx=float(self.v[0]), vy=float(self.v[1]), vz=float(self.v[2]),
            p=float(self.rate[0]), q=float(self.rate[1]), r=float(self.rate[2]),
        )
