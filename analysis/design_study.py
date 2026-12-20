"""Design study of Jaladhi for Indonesian waters, before anything runs in Gazebo.

Writes results.json; plot_study.py makes the figures from it. Takes about half a minute. After a
change of the CAD run cad/jaladhi.py, cad/export_gazebo.py and make_tables.py first.
"""

import concurrent.futures as cf
import csv
import json
import pathlib
import sys

import numpy as np

import frame_strength
import hydro
from simulation import C, Vessel, mix, sea_state

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import hull_form as hf  # noqa: E402

PACK_WH, PACKS, USABLE = 266.4, 4, 0.8  # Blue Robotics 14.8 V 18 Ah; 20 % kept in reserve
# Jetson 10 W, five C920 of 1.3 W, RPLIDAR 3 W, Pixhawk, radio, sensors, converter losses (k)
HOTEL_W = 31.0
CRUISE = 1.5
LIDAR_Z, CAM_Z, WETDECK_Z = 0.671, 1.100, 0.420  # above the keel, from cad/jaladhi.py


def table(name):
    rows = list(
        csv.reader(
            line for line in open(HERE / "data" / f"{name}.csv") if not line.startswith("#")
        )
    )
    return np.array([[np.nan if q == "" else float(q) for q in r[1:]] for r in rows[1:]])


def stability(d):
    v, f = hf.both(121)
    m, cg = d["mass"], np.array(d["cg"])
    z, trim, (tri, vol, cb, g, wet) = hydro.float_at(v, f, m, cg)
    area, cf_, ixx, iyy, (x0, x1) = hydro.waterplane(tri)
    deg = np.arange(0, 91, 2.0)
    gz = hydro.righting_arm(v, f, m, cg, np.radians(deg))
    peak = deg[np.argmax(gz)]
    down = downflooding(d)
    limit = min(peak, 30.0, down)
    q = np.linspace(0, limit, 200)
    under = np.trapz(np.interp(q, deg, gz), np.radians(q))
    up = deg[1:][(gz[1:] < 0)]
    winds = {str(b): weather(d, deg, gz, b, min(down, 50.0)) for b in (10, 15, 20, 25)}
    return dict(
        draught=-z,
        trim_deg=np.degrees(trim),
        displacement=vol,
        wetted=wet,
        waterplane=area,
        lcb=cb[0],
        gmt=ixx / vol + cb[2] - g[2],
        gml=iyy / vol + cb[2] - g[2],
        lwl=x1 - x0,
        heel=deg.tolist(),
        gz=gz.tolist(),
        gz_max=float(gz.max()),
        gz_max_at=float(peak),
        vanishing=float(up[0]) if len(up) else 90.0,
        area_to=float(limit),
        area_have=float(under),
        area_need=0.055 * 30 / limit,
        downflooding=down,
        weather_wind=winds,
    )


def weather(d, deg, gz, roll_back, down):
    """Weather criterion of the IMO Intact Stability Code: highest steady wind at which the
    righting energy still covers a gust (1.5 x the lever) after a roll to windward.

    It compares lever arms with each other, so unlike the fixed areas in m rad of the ship rules it
    also holds for a boat of 1.8 m.
    """
    k = dict(
        line.strip().split(",")
        for line in open(HERE.parent / "ros2_ws/src/jaladhi_gazebo/data/vessel.csv")
        if not line.startswith("#")
    )
    lever = (
        0.5 * 1.17 * 0.95 * float(k["wind_area_side"])
        * (float(k["wind_z"]) - float(k["draught"]) / 2) / (d["mass"] * 9.81)
    )
    q = np.linspace(-60, 90, 3001)
    g = np.sign(q) * np.interp(np.abs(q), deg, gz)
    dq = np.radians(q[1] - q[0])
    best = 0.0
    for v in np.arange(2, 60, 0.25):
        l1, l2 = lever * v * v, 1.5 * lever * v * v
        if l2 >= g.max():
            break
        steady = q[(q >= 0) & (g >= l1)][0]
        zone = (q >= steady - roll_back) & (q <= down)
        bal = np.where(zone, g - l2, 0)
        cross = q[(q >= 0) & (g >= l2)][0]
        end = q[(q > cross) & (g < l2)]
        stop = min(down, end[0]) if len(end) else down
        a = -bal[(q < cross)].sum() * dq
        b = bal[(q >= cross) & (q <= stop)].sum() * dq
        if b < a:
            break
        best = v
    return float(best)


def downflooding(d):
    """Heel at which the lowest cable gland of the electronics box reaches still water."""
    v, f = hf.both(61)
    start = (-0.1, 0.0)
    for h in np.arange(4, 90, 2.0):
        z, th, _ = hydro.float_at(v, f, d["mass"], np.array(d["cg"]), np.radians(h), start)
        start = (z, th)
        p = (
            np.array([(x, y, 0.505) for x in (-0.53, -0.13) for y in (0.16, -0.16)])
            @ hydro.rotation(np.radians(h), th).T
        )
        if (p[:, 2] + z).min() < 0:
            return float(h)
    return 90.0


def speed():
    out = []
    for p in np.r_[0.15:1.01:0.05]:
        k = Vessel()
        k.sea()
        k.run(mix(p, 0, 0), 45, 0.005)
        o = k.out
        watt = o[C["i1"]:C["i4"] + 1].sum() * o[C["volt"]]
        out.append(
            [p, o[C["u"]], watt, o[C["t1"]:C["t4"] + 1].sum(), 0.8 * PACK_WH * PACKS / watt]
        )
    a = np.array(out)
    at = {
        u: [float(np.interp(u, a[:, 1], a[:, j])) for j in (0, 2, 4)]
        for u in (1.0, 1.2, CRUISE, 1.8)
    }
    return dict(
        demand=a[:, 0].tolist(),
        speed=a[:, 1].tolist(),
        watt=a[:, 2].tolist(),
        thrust=a[:, 3].tolist(),
        hours=a[:, 4].tolist(),
        max_speed=float(a[-1, 1]),
        at={
            f"{u}": dict(demand=q[0], watt=q[1], hours=q[2], km=q[2] * u * 3.6)
            for u, q in at.items()
        },
        hotel_hours=USABLE * PACK_WH / HOTEL_W,
    )


def voyage(job):
    """One run in waves with a simple course and speed controller; statistics of the motion."""
    name, heading, seed, seconds = job
    s = sea_state.state(name, seed=seed)
    k = Vessel()
    toward = np.radians(270 - sea_state.SEA_STATES[name][3])
    # heading 0 = into the waves, 180 = waves from behind
    course = toward + np.pi + np.radians(heading)
    k.sea(s["waves"], (0, 0), s["wind"])
    k.place(yaw=course, speed=CRUISE)
    push, rows, dt = 0.62, [], 0.05
    for i in range(int(seconds / dt)):
        roll, pitch, yaw = k.euler
        e = (course - yaw + np.pi) % (2 * np.pi) - np.pi
        push = np.clip(push + 0.03 * (CRUISE - k.out[C["u"]]) * dt * 10, 0.1, 0.9)
        k.run(mix(push, 0, np.clip(1.4 * e - 0.7 * k.out[C["r"]], -0.6, 0.6)), dt, 0.005)
        if i * dt < 15:
            continue
        o = k.out
        r = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        # under the front beam, the two bows
        spots = np.array([(0.11, 0.0), (0.90, 0.35), (0.90, -0.35)])
        eta = k.eta(o[:2] + spots @ r.T)
        wet = o[2] + WETDECK_Z - 0.11 * np.sin(pitch) - eta[0]
        bow = [
            o[2] + 0.36 * np.cos(roll) - 0.9 * np.sin(pitch) + sgn * 0.35 * np.sin(roll) - q
            for sgn, q in ((1, eta[1]), (-1, eta[2]))
        ]
        lidar = LIDAR_Z + o[2]
        rows.append(
            [
                np.degrees(roll), np.degrees(pitch), o[C["az"]], wet, min(bow), np.degrees(e),
                o[C["u"]], min(o[C["d1"]:C["d4"] + 1]),
                o[C["i1"]:C["i4"] + 1].sum() * o[C["volt"]], lidar,
            ]
        )
    a = np.array(rows)

    def rms(q):
        return float(np.sqrt(np.mean((q - q.mean()) ** 2)))

    return dict(
        sea=name,
        heading=heading,
        seed=seed,
        roll=rms(a[:, 0]),
        pitch=rms(a[:, 1]),
        roll_max=float(np.abs(a[:, 0]).max()),
        pitch_max=float(np.abs(a[:, 1]).max()),
        acc=rms(a[:, 2]),
        acc_max=float(np.abs(a[:, 2]).max()),
        wetdeck_min=float(a[:, 3].min()),
        bow_wet=float((a[:, 4] < 0).mean()),
        course=rms(a[:, 5]),
        speed=float(a[:, 6].mean()),
        thruster_min=float(a[:, 7].min()),
        air=float((a[:, 7] < 0.076).mean()),
        watt=float(a[:, 8].mean()),
    )


def main():
    d = json.loads((HERE / "mass.json").read_text())
    out = dict(mass=d["mass"], cg=d["cg"])
    out["stability"] = stability(d)
    out["draught"] = out["stability"]["draught"]
    out["speed"] = speed()
    jobs = [
        (n, h, s, 135)
        for n in sea_state.SEA_STATES
        if n != "flat"
        for h in (0, 45, 90, 135, 180)
        for s in (1, 2, 3)
    ]
    with cf.ProcessPoolExecutor(12) as pool:
        runs = list(pool.map(voyage, jobs, chunksize=1))
    out["seakeeping"] = []
    for n in sea_state.SEA_STATES:
        for h in (0, 45, 90, 135, 180):
            g = [r for r in runs if r["sea"] == n and r["heading"] == h]
            if g:
                worst = dict(
                    roll_max=max, pitch_max=max, acc_max=max, wetdeck_min=min, thruster_min=min
                )
                out["seakeeping"].append(
                    {
                        k: (
                            v
                            if k in ("sea", "heading")
                            else worst.get(k, lambda q: float(np.mean(q)))([r[k] for r in g])
                        )
                        for k, v in g[0].items()
                        if k != "seed"
                    }
                )
    top = max(r["acc_max"] for r in runs)
    factor = max(2.0, 1 + top / 9.81)
    stress, twist = frame_strength.catamaran(d["mass"], factor)
    out["frame"] = dict(
        factor=factor,
        acc_max=top,
        stress={k: v / 1e6 for k, v in stress.items()},
        yield_=frame_strength.YIELD / 1e6,
        twist=twist,
    )
    madura, java, wind = table("wave_madura"), table("wave_java"), table("wind_madura")
    limit = sea_state.SEA_STATES["java_rough"][1]
    out["sea"] = {
        n: dict(
            p50=float(np.nanpercentile(q[:, 0], 50)),
            p90=float(np.nanpercentile(q[:, 0], 90)),
            p95=float(np.nanpercentile(q[:, 0], 95)),
            p99=float(np.nanpercentile(q[:, 0], 99)),
            max=float(np.nanmax(q[:, 0])),
            within=float((q[:, 0] <= limit).mean()),
        )
        for n, q in (("madura", madura), ("java", java))
    }
    out["sea"]["wind"] = dict(
        p50=float(np.nanpercentile(wind[:, 0], 50)),
        p90=float(np.nanpercentile(wind[:, 0], 90)),
        max=float(np.nanmax(wind[:, 0])),
    )
    (HERE / "results.json").write_text(json.dumps(out, indent=1))
    s = out["stability"]
    print(
        f"mass {out['mass']:.2f} kg, draught {s['draught']:.4f} m, trim {s['trim_deg']:.2f}, LWL "
        f"{s['lwl']:.2f}, GMt {s['gmt']:.2f}, GMl {s['gml']:.2f} m"
    )
    print(
        f"largest GZ {s['gz_max']:.3f} m at {s['gz_max_at']:.0f} degrees, gone at "
        f"{s['vanishing']:.0f}; area {s['area_have']:.4f} ({s['area_need']:.4f} needed) m rad "
        f"up to {s['area_to']:.0f} degrees"
    )
    print(
        "cable glands under water at %.0f degrees; IMO weather criterion met up to a wind (m/s), "
        "for a roll to windward (degrees):"
        % s["downflooding"],
        s["weather_wind"],
    )
    print(
        "top speed %.2f m/s;" % out["speed"]["max_speed"],
        {k: {a: round(b, 2) for a, b in v.items()} for k, v in out["speed"]["at"].items()},
        "electronics %.1f h" % out["speed"]["hotel_hours"],
    )
    for r in out["seakeeping"]:
        print(
            "%-13s %3d  roll %4.1f (%4.1f) pitch %4.1f (%4.1f) deg  az %.2f (%.1f)  under deck "
            "%.2f m  bow wet %.1f %%  course %.1f deg  %.2f m/s  thruster %.2f m, air %.1f "
            "%%  %.0f W"
            % (
                r["sea"], r["heading"], r["roll"], r["roll_max"], r["pitch"], r["pitch_max"],
                r["acc"], r["acc_max"], r["wetdeck_min"], 100 * r["bow_wet"], r["course"],
                r["speed"], r["thruster_min"], 100 * r["air"], r["watt"],
            )
        )
    print("frame:", out["frame"])
    print("sea:", out["sea"])


if __name__ == "__main__":
    main()
