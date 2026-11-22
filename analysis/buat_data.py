"""Writes the tables that the physics reads (kapal.csv, lambung.csv and hambatan.csv in
jaladhi_gazebo/data) from the results of cad/jaladhi.py and cad/export_gazebo.py.
"""

import json
import pathlib
import sys

import cv2
import numpy as np

import hydro

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import hull_form as hf  # noqa: E402

DATA = HERE.parent / "ros2_ws" / "src" / "jaladhi_gazebo" / "data"
MODELS = DATA.parent / "models"


def triangles(path):
    """Triangles (n, 3, 3) of an OBJ file."""
    v, f = [], []
    for line in open(path):
        if line.startswith("v "):
            v.append([float(q) for q in line.split()[1:4]])
        elif line.startswith("f "):
            f.append([int(q.split("/")[0]) - 1 for q in line.split()[1:4]])
    return np.array(v)[np.array(f)]


def silhouette(tri, axes, px=0.002):
    """Area above the water and the centre of its outline (second axis is z)."""
    t = tri[(tri[:, :, 2] > 0).all(1)][:, :, axes]
    lo = t.reshape(-1, 2).min(0)
    size = ((t.reshape(-1, 2).max(0) - lo) / px).astype(int) + 3
    im = np.zeros((size[1], size[0]), np.uint8)
    for q in ((t - lo) / px + 1).round().astype(np.int32):
        cv2.fillConvexPoly(im, q, 1)
    y, x = np.nonzero(im)
    return im.sum() * px * px, x.mean() * px + lo[0], y.mean() * px + lo[1]


def main():
    d = json.loads((HERE / "massa.json").read_text())
    v, f = hf.both(121)
    z, trim, (_, vol, cb, _, wet) = hydro.float_at(v, f, d["mass"], d["cg"])
    draught = -z
    print(
        f"massa {d['mass']:.2f} kg, sarat {draught:.4f} m, trim {np.degrees(trim):.2f} derajat, "
        f"luas basah {wet:.3f} m2"
    )

    n = 36
    dx = hf.LOA / n
    with open(DATA / "lambung.csv", "w") as out:
        out.write(
            "# strips of one demihull from cad/hull_form.py: x, keel z, chine y, chine z, deck y, "
            "deck z (m; midship, centre plane, keel line)\n"
        )
        for i in range(n):
            x = -hf.LOA / 2 + (i + 0.5) * dx
            (_, k), (cy, cz), (dy, dz) = hf.section(x)
            out.write(f"{x:.4f},{k:.5f},{cy:.5f},{cz:.5f},{dy:.5f},{dz:.5f}\n")

    one = hf.mesh(161)
    length = 1.66
    x, zz, y = hydro.offsets(one[0], one[1], draught)
    with open(DATA / "hambatan.csv", "w") as out:
        out.write(
            "# calm-water resistance of both hulls without thrusters: speed m/s, N (ITTC 1957 "
            "with form factor 0.2, plus Michell waves with interference)\n0,0\n"
        )
        for u in np.arange(0.2, 3.61, 0.1):
            fr = hydro.friction(u, length, wet)
            wa = hydro.michell(u, x, zz, y, hf.SPACING) if u > 0.45 else 0.0
            out.write(f"{u:.1f},{fr + wa:.3f}\n")

    tri = triangles(MODELS / "jaladhi" / "meshes" / "jaladhi.obj")
    front, _, zf = silhouette(tri, [1, 2])
    side, xs, zs = silhouette(tri, [0, 2])
    keys = dict(
        mass=d["mass"], cg_x=d["cg"][0], cg_y=d["cg"][1], cg_z=d["cg"][2], **d["inertia"],
        spacing=hf.SPACING, draught=draught, wind_area_front=front, wind_area_side=side, wind_x=xs,
        wind_z=zs + draught, battery_ah=72.0, battery_ohm=0.0065,
    )
    for i, (tx, ty, tz, yaw) in d["thrusters"].items():
        keys.update(
            {
                f"thruster{i}_x": tx, f"thruster{i}_y": ty, f"thruster{i}_z": tz,
                f"thruster{i}_yaw": yaw,
            }
        )
    k = d["skeg"]
    aspect = 2 * k["span"] ** 2 / k["area"]  # the hull above it works as a mirror
    # lift slope of a wing with a small aspect ratio (Helmbold)
    slope = 2 * np.pi * aspect / (2 + np.sqrt(aspect ** 2 + 4))
    for i, y in enumerate((hf.SPACING / 2, -hf.SPACING / 2), 1):
        keys.update(
            {
                f"skeg{i}_x": k["x"], f"skeg{i}_y": y, f"skeg{i}_z": k["z"],
                f"skeg{i}_area": k["area"], f"skeg{i}_slope": slope,
            }
        )
    with open(DATA / "kapal.csv", "w") as out:
        out.write(
            "# written by analysis/buat_data.py from the CAD model; m, kg, kg m2, rad; origin "
            "midship, centre line, keel\n"
        )
        for k, q in keys.items():
            out.write(f"{k},{float(q):.6g}\n")
    print(f"luas angin depan {front:.3f} m2 (z {zf:.2f}), samping {side:.3f} m2 (z {zs:.2f})")


if __name__ == "__main__":
    main()
