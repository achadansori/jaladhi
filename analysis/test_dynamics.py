"""The vessel physics against answers that are known without it."""

import ctypes
import json
import pathlib

import numpy as np
import pytest

import rangka
from simulasi import LIB, PKG, C, Kapal, laut, mix

HERE = pathlib.Path(__file__).resolve().parent


def still():
    k = Kapal()
    k.sea()
    return k


def test_floats_at_the_hydrostatic_draught():
    """The strips and the triangle mesh are two separate ways to find the draught."""
    k = still()
    k.run([1500] * 4, 20)
    assert -k.out[C["z"]] == pytest.approx(k.draught, abs=0.001)
    assert np.degrees(np.abs(k.euler[:2])).max() < 0.4


def test_long_waves_carry_the_boat():
    """In waves much longer than the boat it moves up and down like the surface and its deck stays
    parallel to it (the boat is free to turn).
    """
    k = Kapal()
    a, w = 0.4, 2 * np.pi / 7
    k.sea(np.array([[a, w, 0.0, 0.0]]))
    k.run([1500] * 4, 30, 0.005)
    rows = []
    for _ in range(280):
        k.run([1500] * 4, 0.05, 0.005)
        roll, pitch, yaw = k.euler
        # lean of the mast along the waves
        east = np.cos(yaw) * np.sin(pitch) * np.cos(roll) + np.sin(yaw) * np.sin(roll)
        rows.append([k.out[C["z"]], east])
    z, lean = np.ptp(np.array(rows), 0) / 2
    assert z == pytest.approx(a, rel=0.06)
    assert lean == pytest.approx(a * w * w / 9.81, rel=0.12)


def test_heave_period():
    """Mass plus added mass on the spring of the waterplane."""
    k = still()
    k.place(dz=0.04)
    s = []
    for _ in range(300):
        k.run([1500] * 4, 0.01, 0.002)
        s.append(k.out[C["z"]] + k.draught)
    zero = np.nonzero(np.diff(np.sign(np.array(s) - s[-1])))[0] * 0.01
    period = 2 * np.mean(np.diff(zero[:4]))
    strips = np.loadtxt(PKG / "data" / "lambung.csv", delimiter=",")
    beam = 2 * np.array(
        [
            np.interp(k.draught, [r[3], r[5]], [r[2], r[4]])
            if r[3] < k.draught
            else np.interp(k.draught, [r[1], r[3]], [0, r[2]], left=0)
            for r in strips
        ]
    )
    dx = strips[1, 0] - strips[0, 0]
    added = 2 * (1025 * np.pi / 8 * beam ** 2 * 1.1).sum() * dx
    mass = json.loads((HERE / "massa.json").read_text())["mass"]
    want = 2 * np.pi * np.sqrt((mass + added) / (1025 * 9.81 * 2 * beam.sum() * dx))
    assert period == pytest.approx(want, rel=0.08)


def test_steady_speed_balances_thrust_and_drag():
    k = still()
    k.run(mix(0.55, 0, 0), 60)
    u = k.out[C["u"]]
    push = k.out[C["t1"]:C["t4"] + 1].sum() * np.cos(np.pi / 4)
    r = np.loadtxt(PKG / "data" / "hambatan.csv", delimiter=",", comments="#")
    drag = np.interp(u, r[:, 0], r[:, 1]) + 4 * 0.5 * 1025 * 0.6 * 0.0113 * u * u
    assert push == pytest.approx(drag, rel=0.03)


def test_thrusters_follow_the_table():
    """Tied to one place the thrust is the measured static thrust at the voltage of the battery."""
    k = still()
    k.run([1700, 1500, 1500, 1500], 0.8, 0.002)
    k.place()
    k.run([1700, 1500, 1500, 1500], 0.002, 0.002)
    t = np.loadtxt(PKG / "data" / "t200.csv", delimiter=",", comments="#")
    t = t[t[:, 1] == 1700]
    assert k.out[C["t1"]] == pytest.approx(np.interp(k.out[C["volt"]], t[:, 0], t[:, 4]), rel=0.03)


def test_course_stable():
    """With all motors equal the boat keeps its course: the skegs do their work."""
    k = still()
    k.place(speed=1.2)
    k.run(mix(0.5, 0, 0), 30)
    assert abs(np.degrees(k.euler[2])) < 3


def test_mixing_directions():
    for demand, look in (
        (mix(0, 0.5, 0), lambda k: k.out[C["vy"]]),
        (mix(0, 0, 0.5), lambda k: k.out[C["r"]]),
        (mix(0.5, 0, 0), lambda k: k.out[C["vx"]]),
    ):
        k = still()
        k.run(demand, 2)
        assert look(k) > 0.05


def test_sea_has_the_wanted_height():
    s = laut.state("jawa_kasar", seed=4)
    k = Kapal()
    k.sea(s["waves"])
    rng = np.random.default_rng(1)
    eta = np.concatenate([k.eta(rng.uniform(-300, 300, (4000, 2)), t) for t in (0, 100, 200)])
    assert 4 * eta.std() == pytest.approx(s["hs"], rel=0.05)


def test_frame_solver_cantilever():
    r = rangka.Rangka()
    a, b = r.node(0, 0, 0), r.node(1.0, 0, 0)
    r.beam(
        a, b, rangka.E, rangka.SHEAR, rangka.AREA, rangka.INERTIA, rangka.INERTIA, rangka.TORSION
    )
    u, _ = r.solve({b: (0, 0, -100, 0, 0, 0)}, {a: range(6)})
    assert u[b, 2] == pytest.approx(-100 / (3 * rangka.E * rangka.INERTIA))


def test_traffic_waits_for_its_time(tmp_path):
    """A craft with a start time lies still until then, speeds up at 0.25 m/s2, and stops at the
    end of its route; one without sails from the first moment.
    """
    f = tmp_path / "lalu_lintas.csv"
    f.write_text(
        "craft,nanti,perahu,11.5,3.1,0.1,0,0,0,2.2,20\n"
        "route,nanti,200,0,2.2\n"
        "craft,sekarang,perahu,11.5,3.1,0.1,0,50,0,2.2,0\n"
        "route,sekarang,400,50,2.2\n"
    )
    h, out = ctypes.c_void_p(LIB.jal_traffic(str(f).encode())), np.zeros(12)

    def run(t, seconds):
        return LIB.jal_traffic_run(
            h,
            ctypes.c_double(t),
            ctypes.c_double(0.02),
            round(seconds / 0.02),
            out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        )

    run(0, 20)
    assert out[[0, 3]] == pytest.approx([0, 0])
    assert out[[6, 9]] == pytest.approx([44, 2.2], rel=1e-3)
    run(20, 30)
    assert out[[0, 3]] == pytest.approx([2.2 ** 2 / 0.5 + 2.2 * (30 - 8.8), 2.2], rel=1e-2)
    run(50, 150)
    assert abs(out[0] - 200) < 15 and out[3] < 0.01
    LIB.jal_traffic_free(h)
