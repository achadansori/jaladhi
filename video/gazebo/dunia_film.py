"""World and motion for one shot: the sea, sky and models of the simulation, plus a film camera and
a table that says where everything is at each moment.
"""

import math
import pathlib
import re
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/jaladhi_gazebo/scripts"))
import buat_dunia  # noqa: E402
import laut  # noqa: E402
from proyeksi import H, W, aim, project  # noqa: E402,F401

FPS = 30
HULL = {
    "jaladhi": (1.8, 0.9), "perahu": (11.9, 3.4), "jukung": (6.9, 1.2), "tunda": (22.0, 7.5),
    "pelampung_tambat": (1.2, 1.2), "pelampung_merah": (2.4, 2.4), "pelampung_hijau": (2.4, 2.4),
}


def eta(waves, x, y, t, deep=0.0):
    """Surface height at x, y, t (arrays of one shape); 'deep' damps waves that are short against
    the hull.
    """
    out = np.zeros(np.broadcast(x, y, t).shape)
    for a, w, d, p in waves:
        k = w * w / laut.G
        out += (
            a * math.exp(-k * deep) * np.cos(k * (x * math.cos(d) + y * math.sin(d)) - w * t + p)
        )
    return out


def ride(waves, model, t, x, y, yaw):
    """z, roll and pitch of a floating hull: the plane that fits the water under it, as in
    traffic.hpp.
    """
    length, beam = HULL[model]
    s = xx = yy = mx = my = 0
    for i in (-2, -1, 0, 1, 2):
        for j in (-1, 0, 1):
            u, v = i * 0.225 * length, j * 0.4 * beam
            e = eta(
                waves,
                x + np.cos(yaw) * u - np.sin(yaw) * v,
                y + np.sin(yaw) * u + np.cos(yaw) * v,
                t,
                0.1 * beam,
            )
            s, mx, my, xx, yy = s + e, mx + e * u, my + e * v, xx + u * u, yy + v * v
    return s / 15, np.arctan(my / yy), -np.arctan(mx / xx)


def model(name, body):
    return f'\n    <model name="{name}"><static>true</static><link name="l">{body}</link></model>'


def mesh(uri, extra=""):
    return f'<visual name="v"><geometry><mesh><uri>{uri}</uri></mesh></geometry>{extra}</visual>'


def camera(fov, rate=FPS, size=(W, H), samples=4):
    return model("kamera_film", f"""
      <sensor name="film" type="camera">
        <topic>/film</topic>
        <update_rate>{rate}</update_rate>
        <always_on>true</always_on>
        <camera>
          <horizontal_fov>{fov:.5f}</horizontal_fov>
          <image>
            <width>{size[0]}</width><height>{size[1]}</height><format>R8G8B8</format>
            <anti_aliasing>{samples}</anti_aliasing>
          </image>
          <clip><near>0.05</near><far>6000</far></clip>
        </camera>
      </sensor>""")


def state(sea, start=0.0, wind=None, seed=1):
    """Sea state whose clock begins at the moment 'start' of the recorded run."""
    s = laut.state(sea, seed=seed)
    s["waves"][:, 3] -= s["waves"][:, 1] * start
    if wind:
        s["wind"], s["wind_speed"] = laut.wind(*wind), wind[0]
    return s


def build(out, s, sky, fov, tracks, cam, extra="", water=None):
    """tracks: {name: (model, table t x y z roll pitch yaw)}; cam: table t x y z roll pitch yaw; s:
    from state().
    """
    out = pathlib.Path(out)
    keep, buat_dunia.laut.state = buat_dunia.laut.state, lambda *a, **k: s
    body = "".join(
        model(n, mesh(f"model://{m}/meshes/{m}.obj")) for n, (m, _) in tracks.items() if m
    )
    plugin = f"""
    <plugin filename="jaladhi_film" name="jaladhi::FilmSystem">
      <jalur>{out}/jalur.csv</jalur>
    </plugin>"""
    try:
        world = buat_dunia.build(
            out, s["name"], sky=sky, vessel=False, realtime=200.0, step=1 / FPS,
            extra=body + camera(fov) + extra + plugin,
        )
    finally:
        buat_dunia.laut.state = keep
    with open(out / "jalur.csv", "w") as f:
        for n, k in [*((n, k) for n, (_, k) in tracks.items()), ("kamera_film", cam)]:
            f.writelines(f"{n}," + ",".join(f"{v:.6f}" for v in row) + "\n" for row in k)
    for name in ("laut_fs.glsl", "langit_fs.glsl"):
        q = out / name
        t = q.read_text()
        assert t.count("0.22 * pow(s, 90.0)") == 1
        t = t.replace("0.22 * pow(s, 90.0)", "0.26 * pow(s, 60.0) + 0.55 * pow(s, 1100.0)")
        if sky["elevation"] < 15:
            t = re.sub(
                r"ZENITH = vec3\([^)]*\), HORIZON = vec3\([^)]*\), SUNLIGHT = vec3\([^)]*\)",
                "ZENITH = vec3(0.16, 0.25, 0.42), HORIZON = vec3(0.93, 0.62, 0.36), SUNLIGHT = "
                "vec3(1.0, 0.70, 0.38)",
                t,
            )
        q.write_text(t)
    p = out / "laut_fs.glsl"
    text = re.sub(r"PIXEL = [\d.]+", f"PIXEL = {2 * math.tan(fov / 2) / W:.7f}", p.read_text())
    p.write_text(water(text) if water else text)
    return world
