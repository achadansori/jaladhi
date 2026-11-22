"""Checks of hydro.py against shapes with a known answer."""

import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "cad")]
import hull_form  # noqa: E402
import hydro as h  # noqa: E402


def block(length, b, d):
    v = np.array(
        [(x, y, z) for x in (-length / 2, length / 2) for y in (-b / 2, b / 2) for z in (0, d)],
        float,
    )
    f = np.array(
        [
            (0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6),
            (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3),
        ]
    )
    return v, f


def test_block_floats_as_archimedes_says():
    v, f = block(2.0, 0.6, 0.4)
    z, th, (tri, vol, cb, _, wet) = h.float_at(v, f, h.RHO * 2 * 0.6 * 0.15, (0, 0, 0.1))
    assert abs(z + 0.15) < 1e-4 and abs(th) < 1e-4
    assert abs(cb[2] + 0.075) < 1e-4
    assert abs(wet - (2 * 0.6 + 2 * 2.6 * 0.15)) < 1e-3
    area, c, ixx, iyy, _ = h.waterplane(tri)
    assert (
        abs(area - 1.2) < 1e-6
        and abs(ixx - 2 * 0.6 ** 3 / 12) < 1e-6
        and abs(iyy - 0.6 * 8 / 12) < 1e-6
    )


def test_block_righting_arm_follows_the_wall_sided_formula():
    v, f = block(2.0, 0.6, 0.6)
    draft, kg = 0.2, 0.25
    a = np.radians([5.0, 10.0, 20.0])
    bm = 0.6 ** 2 / 12 / draft
    exact = np.sin(a) * (draft / 2 + bm - kg + 0.5 * bm * np.tan(a) ** 2)
    assert np.allclose(h.righting_arm(v, f, h.RHO * 1.2 * draft, (0, 0, kg), a), exact, atol=2e-4)


def test_michell_matches_the_wigley_hull():
    """Thin-ship theory for the Wigley hull (B/L 0.1, T/L 0.0625) has its hump near Fn 0.5, Cw
    about 0.0030 to 0.0045.
    """
    length, b, t = 1.0, 0.1, 0.0625
    x, z = np.linspace(-length / 2, length / 2, 201), np.linspace(-t, 0, 41)
    y = b / 2 * (1 - (2 * x[:, None] / length) ** 2) * (1 - (z[None] / t) ** 2)
    s = 0.1487  # wetted area / L^2 of this hull
    cw = [
        h.michell(fn * np.sqrt(9.81 * length), x, z, y) / (
            0.5 * h.RHO * fn ** 2 * 9.81 * length * s
        )
        for fn in (0.25, 0.316, 0.5)
    ]
    assert cw[0] < 0.0015 and 0.001 < cw[1] < 0.003 and 0.003 < cw[2] < 0.0048


def test_hull_mesh_is_closed_and_outward():
    v, f = hull_form.mesh()
    e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    assert len(np.unique(e, axis=0)) == len(e)  # every edge once in each direction
    assert {(int(a), int(b)) for a, b in e} == {(int(b), int(a)) for a, b in e}
    a, b, c = (v[f[:, i]] for i in range(3))
    vol = np.einsum("ij,ij->", a, np.cross(b, c)) / 6
    x = np.linspace(-hull_form.LOA / 2, hull_form.LOA / 2, 400)
    area = [2 * np.trapz(q[:, 1], q[:, 0]) for q in map(section_width, x)]
    assert abs(vol / np.trapz(area, x) - 1) < 2e-3


def section_width(x):
    q = hull_form.section(x)
    z = np.linspace(q[0, 1], q[-1, 1], 200)
    return np.stack([z, np.interp(z, q[:, 1], q[:, 0])], 1)


def test_hull_floats_with_the_right_weight_and_no_moment():
    v, f = hull_form.both()
    for mass in (34.0, 42.0, 50.0):
        cg = (-0.05, 0.0, 0.3)
        z, th, (_, vol, cb, c, _) = h.float_at(v, f, mass, cg)
        assert abs(h.RHO * vol / mass - 1) < 1e-3 and abs(cb[0] - c[0]) < 1e-3
