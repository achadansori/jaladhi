"""Sound of the video, written to sound.wav. Nothing is sampled: every note, tick and ping is
computed here, most of them from the numbers on screen.
"""

import math
import pathlib
import wave

import numpy as np
from scipy.signal import butter, fftconvolve, sosfilt

import scenes

SR = 48000
N = int(SR * scenes.LENGTH)
dry, wet, pad_bus = (np.zeros((N + 4 * SR, 2)) for _ in range(3))
rng = np.random.default_rng(3)
AT = dict(zip([f.__name__ for f, _ in scenes.SCENES], scenes.STARTS))


def T(d):
    return np.arange(int(SR * d)) / SR


def hz(m):
    return 440 * 2 ** ((m - 69) / 12)


def band(x, lo, av, order=2):
    return sosfilt(butter(order, [lo, av], "bandpass", fs=SR, output="sos"), x)


def put(x, t, gain=1.0, pan=0.0, send=0.12):
    i = int(round(t * SR))
    a = (pan + 1) * math.pi / 4
    if 0 <= i < N:
        s = x[:, None] * np.array([math.cos(a), math.sin(a)]) * gain * 1.414
        dry[i:i + len(x)] += s
        wet[i:i + len(x)] += s * send


# Instruments

def pluck(m, d=0.7, bright=1.0):
    t, f = T(d), hz(m)
    return (
        1.7
        * np.sin(2 * np.pi * f * t + 1.1 * bright * np.exp(-26 * t) * np.sin(6 * np.pi * f * t))
        * np.exp(-6.5 * t) * (1 - np.exp(-900 * t))
    )


def tick(f, d=0.03, k=170):
    t = T(d)
    return 1.8 * np.sin(2 * np.pi * f * t) * np.exp(-k * t) * (1 - np.exp(-2500 * t))


def knock(f=190):
    t = T(0.09)
    return (
        1.7 * (np.sin(2 * np.pi * f * t) + 0.9 * np.sin(2 * np.pi * 2.7 * f * t) * np.exp(-90 * t))
        * np.exp(-48 * t) * (1 - np.exp(-1500 * t))
    )


def kick():
    t = T(0.32)
    return (
        0.55 * np.sin(2 * np.pi * (46 * t + 80 / 36 * (1 - np.exp(-36 * t)))) * np.exp(-11 * t)
        * (1 - np.exp(-900 * t))
    )


def hat(d=0.05):
    t = T(d)
    return (
        sosfilt(butter(4, 7500, "highpass", fs=SR, output="sos"), rng.normal(size=len(t)))
        * np.exp(-85 * t)
    )


def rim():
    t = T(0.12)
    return (
        0.7 * np.sin(2 * np.pi * 1720 * t) * np.exp(-150 * t)
        + 0.5 * band(rng.normal(size=len(t)), 1200, 5200) * np.exp(-60 * t)
    )


def bass(m, d):
    t, f = T(d), hz(m)
    return (
        0.5
        * (
            np.sin(2 * np.pi * f * t) + 0.65 * np.sin(4 * np.pi * f * t)
            + 0.42 * np.sin(6 * np.pi * f * t) + 0.22 * np.sin(8 * np.pi * f * t)
        )
        * np.exp(-1.6 * t) * np.minimum(1, t / 0.008) * np.minimum(1, (d - t) / 0.05)
    )


def ping(f=1180, d=1.6):
    t = T(d)
    return (
        (np.sin(2 * np.pi * f * t) + 0.25 * np.sin(2 * np.pi * 2.01 * f * t) * np.exp(-9 * t))
        * np.exp(-4.2 * t) * (1 - np.exp(-500 * t))
    )


def low(d=0.9):
    t = T(d)
    return (
        0.6 * np.sin(2 * np.pi * (38 * t + 40 / 14 * (1 - np.exp(-14 * t)))) * np.exp(-4.5 * t)
        * (1 - np.exp(-300 * t))
    )


def glide(fs, d):
    f = np.interp(T(d), np.linspace(0, d, len(fs)), fs)
    ph = 2 * np.pi * np.cumsum(f) / SR
    t = T(d)
    return (
        (np.sin(ph) + 0.18 * np.sin(2 * ph)) * np.minimum(1, t / 0.03)
        * np.minimum(1, (d - t) / 0.06)
    )


def pad(notes, t0, d, gain=1.0):
    t = T(d + 0.7)
    env = np.minimum(1, t / 0.45) ** 1.5 * np.clip((d + 0.7 - t) / 0.8, 0, 1) ** 1.5
    i = int(t0 * SR)
    for m in notes:
        for ch in (0, 1):
            for cents in (-5, 4):
                f = hz(m + cents / 100)
                x = sum(
                    np.sin(2 * np.pi * f * k * t + rng.uniform(0, 6.28)) / k
                    * math.exp(-f * k / 1400)
                    for k in range(1, max(2, int(4200 / f)) + 1)
                )
                x = x * env * (1 + 0.12 * np.sin(2 * np.pi * 0.21 * t + rng.uniform(0, 6.28)))
                pad_bus[i:i + len(x), ch] += x[:len(pad_bus) - i] * gain / len(notes)


# Harmony: the problem in A minor, the vessel in C major
Am = (45, 52, 59, 60, 64)
F = (41, 53, 57, 60, 64)
Dm = (38, 53, 57, 60, 64)
E7 = (40, 52, 57, 59, 62)
C = (48, 55, 59, 62, 64)
G = (43, 55, 57, 59, 62)
Em = (40, 55, 59, 62, 64)
# here the vessel comes into view
op, cl, en, wf, d1, d7, tu, ma, me, ca, se, av, ru, ed = (
    AT[n]
    for n in (
        "opening", "climate", "energy", "wind_farm", "one_dot", "seven_dots", "turbines", "mast",
        "measuring", "camera", "sensors", "avoiding", "random_runs", "ending",
    )
)
go = ma + 2.5
CHORDS = [
    (op, Am), (op + 1.5, F), (cl, Dm), (cl + 1.35, Am), (en, F), (wf, C), (d1, Am), (d1 + 1.1, Dm),
    (d7, F), (d7 + 1.5, Dm), (tu, Am), (tu + 1.5, F), (ma, Dm), (ma + 1.5, E7), (go, C), (me, F),
    (me + 2.5, G), (ca, Am), (se, F), (se + 1.5, G), (av, Am), (av + 1.5, F), (av + 3.0, G),
    (av + 4.0, C), (ru, Am), (ru + 1.0, F), (ru + 1.5, G), (ed, F), (ed + 0.75, G), (ed + 1.5, C),
]


def chord(t):
    return [c for a, c in CHORDS if a <= t + 1e-6][-1]


for (a, c), b in zip(CHORDS, [a for a, _ in CHORDS[1:]] + [scenes.LENGTH + 1]):
    pad(c[1:], a, b - a, 1.0 if a < go else 1.15)


# Pulse
kicks = []


def beat(t, g=1.0):
    put(kick(), t, 0.85 * g, 0, 0.02)
    kicks.append(t)


def root(t):
    r = chord(t)[0]
    return r - (12 if r > 43 else 0)


for t in np.arange(cl, ma + 1.5, 1.0):
    beat(t, 0.62)
for t in np.arange(cl, ma + 1.5, 0.5):
    put(bass(root(t), 0.42), t, 0.34, 0, 0.02)


def quiet(t):
    """The depth, the danger and the end stand alone."""
    return me + 2.5 <= t < me + 4.99 or av - 0.01 <= t < av + 1.5 or ed <= t


for t in np.arange(go, scenes.LENGTH - 1, 0.5):
    if quiet(t):
        continue
    beat(t, 0.8)
    if round(t * 2) % 2:
        put(rim(), t, 0.16, 0.15, 0.18)
    put(hat(), t + 0.25, 0.13, -0.25, 0.05)
    put(bass(root(t), 0.22), t, 0.42, 0, 0.02)
    put(bass(root(t) + 12, 0.18), t + 0.25, 0.22, 0, 0.02)
for n, t in enumerate(np.arange(go, ed, 0.125)):
    if quiet(t):
        continue
    c = chord(t)
    put(
        pluck(c[1 + [0, 2, 3, 1, 3, 2, 1, 2][n % 8]] + 12, 0.4, 0.6),
        t,
        0.055 + 0.02 * (n % 4 == 0),
        0.45 * math.sin(n * 0.9),
        0.35,
    )


# Sea and wind

def noise(t0, d, lo, hi, gain, every, deep, edge=0.12):
    """Filtered noise that swells about once in 'every' seconds, different on the left and right.
    """
    t = T(d + edge)
    env = np.minimum(1, t / edge) * np.minimum(1, (d + edge - t) / edge)
    i = int(t0 * SR)
    for ch in (0, 1):
        w = 1 - deep * (0.5 + 0.5 * np.sin(2 * np.pi * t / every + 1.7 * ch + t0))
        x = band(rng.normal(size=len(t)), lo, hi, 1) * env * w * gain
        dry[i:i + len(x), ch] += x
        wet[i:i + len(x), ch] += 0.1 * x


for a, d, g in (
    (op, 3.0, 0.11), (wf, 2.0, 0.045), (tu, 3.5, 0.045), (ma, 2.5, 0.05), (go, 2.5, 0.10),
    (me, 2.4, 0.08), (ca, 3.0, 0.10), (se, 3.0, 0.07), (av, 5.0, 0.06), (ed, 3.5, 0.12),
):
    noise(a, d, 180, 1500, g, 2.7, 0.65)
noise(me, 2.4, 500, 1700, 0.16, 1.3, 0.7)
noise(ma, 2.4, 450, 1200, 0.06, 1.9, 0.6)


def sweep(t0, d, lo0, hi0, lo1, hi1, gain, pan=0.0):
    z = T(d)
    w = rng.normal(size=len(z))
    h = z / d
    put(
        (band(w, lo0, hi0) * (1 - h) + band(w, lo1, hi1) * h) * np.sin(np.pi * h) ** 1.3,
        t0,
        gain,
        pan,
        0.3,
    )


# blades passing
for a, n, step in ((wf, 2, 0.9), (tu, 4, 0.85)):
    for k in range(n):
        sweep(a + 0.1 + step * k, 0.8, 200, 700, 120, 380, 0.17, 0.4 * (-1) ** k)


# The pictures

def paper(t):
    """The sheet of paper opens or closes."""
    z = T(0.24)
    put(
        band(rng.normal(size=len(z)), 1500, 6000) * np.sin(np.pi * z / 0.24) ** 1.2,
        t,
        0.06,
        -0.2,
        0.1,
    )


for a in (cl, wf, d1, tu, ru, ed):
    paper(a)
put(low(1.2), op, 0.75)
for a, m, q in ((0.0, 69, -0.3), (0.25, 76, 0.3), (1.5, 72, -0.2), (1.75, 77, 0.3)):
    put(pluck(m, 1.6), op + a, 0.17, q, 0.5)
# 146 years: pitch = temperature
for i, v in enumerate(scenes.TEMP):
    put(
        tick(330 * 2 ** ((v + 0.5) * 1.75), 0.05, 95),
        cl + 0.2 + 1.05 * i / (scenes.N + 12),
        0.09 + 0.05 * i / scenes.N,
        -0.8 + 1.6 * i / scenes.N,
        0.3,
    )
put(low(), cl + 1.4, 0.75)
for m, p in ((69, -0.4), (76, 0.4), (83, 0)):
    put(pluck(m, 1.2), cl + 1.4, 0.13, p, 0.4)
for j in range(100):
    put(
        tick(900 + 300 * (j >= 77), 0.03),
        en + 0.10 + 0.45 * (j / 100) ** 0.8,
        0.06,
        -0.8 + 1.6 * j / 100,
        0.2,
    )
put(low(), en + 0.55, 0.7)
put(pluck(65, 1.0), en + 0.55, 0.16, -0.3, 0.4)
put(pluck(72, 1.0), en + 0.65, 0.14, 0.4, 0.4)
for k, (m, q) in enumerate(((72, -0.4), (76, 0.1), (79, 0.4))):
    put(pluck(m, 1.3), wf + 0.25 * k, 0.15, q, 0.45)
west = (scenes.MX - 100) / 1720
for i in range(1000):
    put(
        tick(rng.uniform(1500, 5200), 0.02, 300),
        d1 + 0.2 + 0.5 * west[i] + rng.uniform(0, 0.15),
        0.022,
        -0.8 + 1.6 * west[i],
        0.3,
    )
# one dot in a thousand
put(ping(880, 2.0), d1 + 1.12, 0.24, 0.1, 0.6)
put(low(), d1 + 1.12, 0.6)
# seven dots
sweep(d7 + 0.3, 1.1, 300, 900, 900, 2600, 0.10)
for m, i in zip((69, 72, 74, 76, 79, 81, 84), sorted(scenes.GOOD, key=lambda i: scenes.MX[i])):
    put(pluck(m, 0.9), d7 + 0.40 + 0.8 * west[i], 0.18, -0.8 + 1.6 * west[i], 0.4)
put(low(), d7 + 1.6, 0.5)
f7 = 220 * 2 ** 1.65
put(glide(np.geomspace(220, f7, 30), 0.65), tu + 0.55, 0.09, -0.3, 0.35)
put(
    glide(np.r_[np.geomspace(220, f7 * 0.63, 20), [f7 * 0.63] * 6, f7 * 0.56], 0.8),
    tu + 1.35,
    0.10,
    0.4,
    0.35,
)
put(low(), tu + 2.0, 0.65)
sweep(ma + 0.7, 2.2, 900, 2600, 200, 700, 0.15)
put(low(1.1), ma, 0.55)
for k, m in enumerate((74, 72, 69, 65)):
    put(pluck(m, 1.0), ma + 0.1 + 0.125 * k, 0.12, 0.2, 0.4)
put(low(1.2), go, 0.8)
for k, (m, q) in enumerate(((72, -0.4), (76, 0.0), (79, 0.4), (84, 0.1))):
    put(pluck(m, 1.1), go + 0.15 + 0.25 * k, 0.19, q, 0.4)
put(tick(1320, 0.12, 40), me + 0.6, 0.20, -0.5, 0.3)
put(tick(1760, 0.12, 40), me + 0.7, 0.20, -0.5, 0.3)
sweep(me + 2.42, 1.2, 900, 3000, 120, 420, 0.22)
put(low(1.3), me + 2.45, 0.8)
# echo sounder and echo
put(ping(1180, 1.8), me + 3.45, 0.36, 0, 0.7)
put(ping(1180), me + 4.42, 0.17, 0.2, 0.9)
put(low(), me + 3.95, 0.5)
for k in range(4):
    put(tick(1500 + 250 * k, 0.05, 80), ca + 0.35 + 0.1 * k, 0.12, 0.2, 0.2)
put(ping(1320, 0.7), ca + 0.75, 0.18, 0.2, 0.3)
put(glide(np.geomspace(300, 900, 20), 0.75), se + 0.12, 0.06, 0.1, 0.4)
put(ping(988, 1.0), se + 0.8, 0.18, 0.2, 0.5)
for k in range(60):
    put(
        tick(2500, 0.015, 300),
        se + 1.55 + k / 41,
        0.05,
        0.6 * math.sin(2 * np.pi * 1.7 * k / 41),
        0.1,
    )
put(ping(1320, 0.7), se + 2.1, 0.18, 0.5, 0.3)
# danger
for k in range(2):
    put(knock(330), av + 0.5 + 0.5 * k, 0.5, -0.2, 0.3)
    put(pluck(75, 0.5, 1.4), av + 0.5 + 0.5 * k, 0.24, 0.2, 0.3)
    put(pluck(69, 0.5, 1.4), av + 0.625 + 0.5 * k, 0.24, 0.2, 0.3)
put(low(1.2), av + 0.5, 0.6)
sweep(av + 1.45, 0.8, 300, 800, 700, 2200, 0.13, 0.3)
for a, m, q in (
    (1.5, 77, -0.3), (3.0, 79, 0.0), (4.0, 72, -0.4), (4.0, 76, 0.0), (4.0, 79, 0.4),
    (4.125, 84, 0.1),
):
    put(pluck(m, 1.2), av + a, 0.16, q, 0.45)
# 337 crashes
for n in range(337):
    put(
        knock(rng.uniform(150, 260)),
        ru + 0.45 + 0.42 * n / 337 + rng.uniform(0, 0.05),
        0.055,
        rng.uniform(-0.8, 0.0),
        0.12,
    )
put(low(1.1), ru + 0.95, 0.6)
# and none
for n in range(400):
    put(
        tick(hz((72, 74, 76, 79, 81, 84, 86, 88)[n % 8]), 0.08, 60),
        ru + 1.15 + 0.42 * n / 400 + rng.uniform(0, 0.05),
        0.026,
        rng.uniform(0.0, 0.8),
        0.35,
    )
for m, q in ((71, -0.4), (74, 0), (79, 0.4)):
    put(pluck(m, 1.2), ru + 1.6, 0.14, q, 0.45)
put(low(1.2), ed, 0.5)
put(low(1.4), ed + 1.5, 0.75)
for a, m, q in (
    (0.0, 72, -0.3), (0.0, 77, 0.2), (0.75, 74, 0.3), (0.75, 79, -0.1), (1.5, 76, -0.3),
    (1.5, 84, 0.3), (1.75, 88, 0.1),
):
    put(pluck(m, 1.9, 0.7), ed + a, 0.19, q, 0.5)


# Mix
duck = np.ones(len(dry))
d = T(0.38)
shape = 1 - 0.42 * np.exp(-9 * d) * np.clip((0.38 - d) / 0.1, 0, 1)
for t in kicks:
    i = int(t * SR)
    duck[i:i + len(d)] = np.minimum(duck[i:i + len(d)], shape)
pad_bus *= duck[:, None]
mixdown = dry + 0.36 * pad_bus
z = T(1.7)
send = wet + 0.10 * pad_bus
for ch in (0, 1):
    ir = sosfilt(
        butter(2, [280, 5200], "bandpass", fs=SR, output="sos"),
        rng.normal(size=len(z)) * np.exp(-4.4 * z),
    )
    mixdown[:, ch] += 0.9 * fftconvolve(send[:, ch], ir / np.sqrt((ir ** 2).sum()))[:len(dry)]
mixdown = sosfilt(butter(2, 30, "highpass", fs=SR, output="sos"), mixdown, axis=0)[:N]
fade = np.minimum(1, np.maximum(0, (scenes.LENGTH - 0.02 - np.arange(N) / SR) / 0.9)) ** 1.3
mixdown *= fade[:, None]
mixdown = np.tanh(mixdown / np.percentile(np.abs(mixdown), 99.95) * 0.95)
with wave.open(str(pathlib.Path(__file__).with_name("sound.wav")), "wb") as w:
    w.setnchannels(2)
    w.setsampwidth(2)
    w.setframerate(SR)
    w.writeframes((mixdown * 0.8 * 32767).astype("<i2").tobytes())
print(f"{scenes.LENGTH:.1f} s, peak {np.abs(mixdown).max():.2f}")
