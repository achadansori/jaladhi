"""Writes the OBJ meshes and model.sdf files of the package jaladhi_gazebo from jaladhi.FCStd and
obstacles.FCStd.

    cad/run_cad.sh export_gazebo.py

It reads the FCStd files as they are, so changes made by hand in FreeCAD come along.
"""

import collections
import json
import os
import pathlib
import sys
import time
import traceback

import FreeCAD as App
import FreeCADGui as Gui
import MeshPart
import numpy as np

HERE = pathlib.Path(os.environ.get("JALADHI_CAD") or pathlib.Path(__file__).resolve().parent)
OUT = HERE.parent / "ros2_ws" / "src" / "jaladhi_gazebo" / "models"
LOG = open(HERE / "export.log", "w")
t0 = time.time()


def log(*a):
    print(f"{time.time() - t0:5.1f} s", *a, file=LOG, flush=True)


def world_shape(obj, stop=None):
    """Shape of a feature in the frame of the document, or of the group 'stop'."""
    s, pl = obj.Shape.copy(), App.Placement()
    p = obj
    while True:
        up = [q for q in p.InList if q.TypeId == "App::Part"]
        if not up or up[0].Name == stop:
            break
        p = up[0]
        pl = p.Placement.multiply(pl)
    s.Placement = pl.multiply(s.Placement)
    return s


def corners(points, facets, crease=0.80):
    """Normal of every corner: the average of the neighbouring facets that lie within the crease
    angle, so edges stay sharp.
    """
    p, f = np.asarray(points, float), np.asarray(facets, int)
    n = np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]])
    size = np.linalg.norm(n, axis=1)
    f, n, size = f[size > 1e-9], n[size > 1e-9], size[size > 1e-9]
    unit = n / size[:, None]
    at_ = collections.defaultdict(list)
    for i, t in enumerate(f):
        for k in t:
            at_[k].append(i)
    out = np.empty((len(f), 3, 3))
    for i, t in enumerate(f):
        for j, k in enumerate(t):
            near = at_[k]
            out[i, j] = (
                n[[q for q in near if unit[q] @ unit[i] > crease]].sum(0)
                if len(near) > 1
                else n[i]
            )
    return p, f, out / np.linalg.norm(out, axis=2, keepdims=True)


def write_obj(name, parts, origin, tolerance, folder="meshes"):
    """parts: (shape, colour, transparency). One OBJ in metres with one material per colour.
    Returns the triangles too, for the labels of the dataset.
    """
    d = OUT / name / folder
    d.mkdir(parents=True, exist_ok=True)
    groups = collections.defaultdict(list)
    for shape, colour, alpha in parts:
        groups[tuple(round(c, 3) for c in colour[:3]) + (alpha,)].append(shape)
    nv = nn = 0
    soup = []
    with open(d / f"{name}.obj", "w") as f, open(d / f"{name}.mtl", "w") as m:
        f.write(f"mtllib {name}.mtl\no {name}\n")
        for i, (key, shapes) in enumerate(sorted(groups.items())):
            r, g, b, a = key
            m.write(
                f"newmtl m{i}\nKa {r:.3f} {g:.3f} {b:.3f}\nKd {r:.3f} {g:.3f} {b:.3f}\nKs 0.10 "
                f"0.10 0.10\nNs 30\nd {1 - a / 100:.2f}\n\n"
            )
            f.write(f"usemtl m{i}\n")
            for s in shapes:
                mesh = MeshPart.meshFromShape(
                    Shape=s, LinearDeflection=tolerance, AngularDeflection=0.7, Relative=False
                )
                pts, facets = mesh.Topology
                if not facets:
                    continue
                p, t, n = corners([(q.x, q.y, q.z) for q in pts], facets)
                p = (p - origin) / 1000
                table, where = {}, np.empty(t.shape, int)
                for k in np.ndindex(t.shape):
                    where[k] = table.setdefault(tuple(np.round(n[k], 3)), len(table))
                f.write("".join("v %.4f %.4f %.4f\n" % tuple(q) for q in p))
                f.write("".join("vn %.3f %.3f %.3f\n" % q for q in table))
                f.write(
                    "".join(
                        "f " + " ".join(f"{u + 1 + nv}//{w + 1 + nn}" for u, w in zip(x, y)) + "\n"
                        for x, y in zip(t, where)
                    )
                )
                nv, nn = nv + len(p), nn + len(table)
                soup.append(p[t])
    soup = np.concatenate(soup)
    return soup, soup.reshape(-1, 3).min(0), soup.reshape(-1, 3).max(0)


def visible(doc, name=None):
    """Features with their colour, optionally only those inside one App::Part."""
    for o in doc.Objects:
        if o.TypeId != "Part::Feature":
            continue
        p, inside = o, name is None
        while not inside:
            up = [q for q in p.InList if q.TypeId == "App::Part"]
            if not up:
                break
            p = up[0]
            inside = p.Name == name
        if inside:
            v = Gui.getDocument(doc.Name).getObject(o.Name)
            yield o, v.ShapeColor, v.Transparency


def config(name, text):
    (OUT / name / "model.config").write_text(f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <description>{text}</description>
</model>
""")


def main():
    only = os.environ.get("EXPORT", "")
    if only != "obstacles":
        mass = json.loads((HERE.parent / "analysis" / "mass.json").read_text())
        draught = (
            json.loads((HERE.parent / "analysis" / "results.json").read_text())["draught"]
            if (HERE.parent / "analysis" / "results.json").exists()
            else 0.106
        )
        doc = App.openDocument(str(HERE / "jaladhi.FCStd"))
        parts = [(world_shape(o), c, a) for o, c, a in visible(doc)]
        soup, lo, hi = write_obj("jaladhi", parts, (0, 0, draught * 1000), 0.8)
        log(
            f"jaladhi: {len(soup)} triangles, x {lo[0]:.2f}..{hi[0]:.2f}, y "
            f"{lo[1]:.2f}..{hi[1]:.2f}, z {lo[2]:.2f}..{hi[2]:.2f} m, mass {mass['mass']:.2f} kg"
        )
        App.closeDocument(doc.Name)
    if only != "jaladhi":
        doc = App.openDocument(str(HERE / "obstacles.FCStd"))
        size = {}
        for grp in [o for o in doc.Objects if o.TypeId == "App::Part"]:
            parts = [(world_shape(o, grp.Name), c, a) for o, c, a in visible(doc, grp.Name)]
            tol = (
                15
                if grp.Name in ("platform", "tug")
                else 6
                if grp.Name in ("fishing_boat", "jukung")
                else 2
            )
            soup, lo, hi = write_obj(grp.Name, parts, (0, 0, 0), tol)
            size[grp.Name] = dict(
                label=grp.Label,
                lo=[round(float(q), 3) for q in lo],
                hi=[round(float(q), 3) for q in hi],
                triangles=len(soup),
            )
            np.save(OUT / grp.Name / "meshes" / "triangles.npy", soup.astype(np.float32))
            log(
                f"{grp.Name}: {len(soup)} triangles, x {lo[0]:.2f}..{hi[0]:.2f}, y "
                f"{lo[1]:.2f}..{hi[1]:.2f}, z {lo[2]:.2f}..{hi[2]:.2f} m"
            )
            config(grp.Name, grp.Label)
            (OUT / grp.Name / "model.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{grp.Name}">
    <static>true</static>
    <link name="body">
      <visual name="{grp.Name}">
        <geometry><mesh><uri>model://{grp.Name}/meshes/{grp.Name}.obj</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
""")
        (OUT / "dimensions.json").write_text(json.dumps(size, indent=1))
    log("done")


code = 0
try:
    main()
except BaseException:
    log(traceback.format_exc())
    code = 1
LOG.close()
sys.stdout.flush()
os._exit(code)
