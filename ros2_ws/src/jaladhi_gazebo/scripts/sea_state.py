"""Sea states of Indonesian waters as a list of waves; the physics, the water shader and the study
all use the same list.

Wave height, period and direction: Open-Meteo marine hindcast 2024-2025, 17,544 hours each, for
7.625 S 113.292 E (Madura Strait, near Gili Ketapang) and 6.625 S 113.292 E (Java Sea). Peak period
= 1.107 x mean period (JONSWAP with gamma 3.3). Spreading and gusts (k).
"""

import numpy as np

G = 9.81
# label                                             Hs m  Tp s  from deg  wind m/s  wind from deg
SEA_STATES = {
    "flat": ("Flat water, only for tests", 0.0, 3.0, 0, 0.0, 0),
    "strait_calm": ("Madura Strait, median", 0.14, 3.3, 65, 3.6, 175),
    "strait_waves": ("Madura Strait, 95 % of the time below this", 0.44, 3.6, 119, 8.1, 119),
    "java": ("Java Sea, median", 0.58, 4.7, 46, 6.0, 46),
    "java_rough": ("Java Sea, 90 % of the time below this", 1.08, 5.5, 35, 9.0, 35)}


def spectrum(w, hs, tp, gamma=3.3):
    """JONSWAP energy density in m2 s, scaled so that the significant height is hs."""
    wp = 2 * np.pi / tp
    s = np.where(w <= wp, 0.07, 0.09)
    shape = (
        w ** -5.0 * np.exp(-1.25 * (wp / w) ** 4)
        * gamma ** np.exp(-((w - wp) ** 2) / (2 * s ** 2 * wp ** 2))
    )
    q = np.linspace(0.3 * wp, 12 * wp, 20000)
    s = np.where(q <= wp, 0.07, 0.09)
    ref = (
        q ** -5.0 * np.exp(-1.25 * (wp / q) ** 4)
        * gamma ** np.exp(-((q - wp) ** 2) / (2 * s ** 2 * wp ** 2))
    )
    return shape * hs ** 2 / 16 / np.trapz(ref, q)


def waves(hs, tp, coming_from, n=36, seed=1, shortest=0.7, spread=22.0):
    """n rows of amplitude, angular frequency, direction the wave travels to (radians, east = 0,
    north = 90 degrees), phase.

    Bands grow geometrically up to waves of 'shortest' metres, with a little jitter so the sea does
    not repeat itself.
    """
    if hs <= 0:
        return np.zeros((0, 4))
    rng = np.random.default_rng(seed)
    wp, top = 2 * np.pi / tp, np.sqrt(2 * np.pi * G / shortest)
    edge = np.geomspace(0.62 * wp, top, n + 1)
    edge[1:-1] *= 1 + rng.uniform(-0.25, 0.25, n - 1) * (edge[1] / edge[0] - 1)
    out = np.zeros((n, 4))
    for i in range(n):
        q = np.linspace(edge[i], edge[i + 1], 40)
        e = spectrum(q, hs, tp)
        m0 = np.trapz(e, q)
        w = np.trapz(e * q, q) / m0
        towards = (
            np.radians(270 - coming_from)
            + np.radians(spread) * rng.standard_normal() * min(1.6, (w / wp) ** 0.5)
        )
        out[i] = np.sqrt(2 * m0), w, towards, rng.uniform(0, 2 * np.pi)
    out[:, 0] *= hs / 4 / np.sqrt((out[:, 0] ** 2).sum() / 2)
    return out


def wind(speed, coming_from):
    """Vector towards which the wind blows, east and north."""
    a = np.radians(270 - coming_from)
    return np.array([np.cos(a), np.sin(a)]) * speed


def state(name, seed=1):
    label, hs, tp, d, u, du = SEA_STATES[name]
    return dict(
        name=name,
        label=label,
        hs=hs,
        tp=tp,
        waves=waves(hs, tp, d, seed=seed),
        wind=wind(u, du),
        wind_speed=u,
    )


def write(path, waves_, current=(0, 0), wind_=(0, 0), gust=0.12, note=""):
    with open(path, "w") as f:
        f.write(f"# {note}\n")
        f.write("# wave: amplitude m, angular frequency rad/s, ")
        f.write("direction rad (east 0, north pi/2), phase rad\n")
        f.write(f"current,{current[0]:.4f},{current[1]:.4f}\n")
        f.write(f"wind,{wind_[0]:.4f},{wind_[1]:.4f},{gust}\n")
        for w in waves_:
            f.write("wave,%.6f,%.6f,%.6f,%.6f\n" % tuple(w))
