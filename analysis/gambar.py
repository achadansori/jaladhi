"""Charts of the design study: hasil.json to docs/gambar/*.png."""

import json
import pathlib

import numpy as np

from analisis import CRUISE, table
from gaya import BLUE, INK, ORANGE, RAMP, dot, limit, plt, save
from simulasi import laut

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE.parent / "docs" / "gambar"
OUT.mkdir(parents=True, exist_ok=True)
d = json.loads((HERE / "hasil.json").read_text())
NAMES = [n for n in laut.SEA_STATES if n != "datar"]


def koma(v, n=1):
    return f"{v:.{n}f}".replace(".", ",")


def seas():
    fig, ax = plt.subplots(figsize=(7.2, 4.0))
    for name, col, lab, at in (
        ("wave_madura", BLUE, "Selat Madura", 0.52), ("wave_jawa", ORANGE, "Laut Jawa", 1.36)
    ):
        h = np.sort(table(name)[:, 0])
        p = np.arange(1, len(h) + 1) / len(h) * 100
        ax.plot(h[::20], p[::20], color=col, label=lab)
        ax.annotate(
            lab, (at, np.interp(at, h, p)), xytext=(8, -10), textcoords="offset points", color=INK
        )
    limit(ax, laut.SEA_STATES["jawa_kasar"][1], "batas desain Hs 1,08 m", "x", 0.30, "left")
    ax.set(
        xlim=(0, 2.4),
        ylim=(0, 101),
        xlabel="tinggi gelombang signifikan Hs (m)",
        ylabel="% waktu di bawah nilai itu",
        title="Gelombang 2024-2025, per jam (Open-Meteo)",
    )
    ax.legend(loc="lower right")
    save(fig, OUT / "laut.png")


def stability():
    s = d["stability"]
    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    ax.plot(s["heel"], np.array(s["gz"]) * 100, color=BLUE)
    dot(ax, s["gz_max_at"], s["gz_max"] * 100, BLUE)
    ax.annotate(
        f"maks {koma(s['gz_max'] * 100)} cm di {s['gz_max_at']:.0f}°",
        (s["gz_max_at"], s["gz_max"] * 100),
        xytext=(8, 4),
        textcoords="offset points",
    )
    worst = max(r["roll_max"] for r in d["seakeeping"])
    limit(ax, worst, f"oleng terbesar\ndi simulasi {worst:.0f}°", "x", 0.22, "left")
    dot(ax, s["vanishing"], 0, BLUE)
    ax.annotate(
        f"terbalik setelah {s['vanishing']:.0f}°",
        (s["vanishing"], 0),
        xytext=(6, 10),
        textcoords="offset points",
    )
    ax.set(
        xlim=(0, 80),
        ylim=(-12, 33),
        xlabel="sudut oleng (derajat)",
        ylabel="lengan penegak GZ (cm)",
        title="Stabilitas: lengan penegak terhadap sudut oleng",
    )
    save(fig, OUT / "stabilitas.png")


def speed():
    s = d["speed"]
    fig, axs = plt.subplots(1, 2, figsize=(9.6, 3.7))
    u = np.array(s["speed"])
    for ax, y, unit, title, k in (
        (axs[0], s["watt"], "daya thruster (W)", "Daya di air tenang", "watt"),
        (axs[1], s["hours"], "jam sampai baterai 20 %", "Lama berlayar", "hours"),
    ):
        ax.plot(u, y, color=BLUE)
        v = s["at"][str(CRUISE)][k]
        dot(ax, CRUISE, v, BLUE)
        ax.annotate(
            f"{koma(CRUISE)} m/s: {v:.0f} W"
            if k == "watt"
            else f"{koma(CRUISE)} m/s: {koma(v)} jam",
            (CRUISE, v),
            xytext=(-8, 8) if k == "watt" else (6, 8),
            textcoords="offset points",
            ha="right" if k == "watt" else "left",
        )
        ax.set(xlim=(0.6, 2.3), xlabel="kecepatan (m/s)", ylabel=unit, title=title)
    axs[0].set_ylim(0, 1600)
    axs[1].set_ylim(0, 12)
    fig.tight_layout(w_pad=3)
    save(fig, OUT / "kecepatan.png")


def motions():
    fig, axs = plt.subplots(1, 3, figsize=(12.4, 3.9))
    for ax, key, title in (
        (axs[0], "roll", "Oleng (roll), RMS"),
        (axs[1], "pitch", "Angguk (pitch), RMS"),
        (axs[2], "watt", "Daya thruster pada 1,5 m/s"),
    ):
        for n, col in zip(NAMES, RAMP):
            r = [q for q in d["seakeeping"] if q["sea"] == n]
            place, height = laut.SEA_STATES[n][0].split(",")[0], laut.SEA_STATES[n][1]
            ax.plot(
                [q["heading"] for q in r],
                [q[key] for q in r],
                color=col,
                label=f"{place}, Hs {koma(height, 2)} m",
            )
        ax.set(
            xticks=[0, 45, 90, 135, 180],
            xticklabels=["depan", "45°", "samping", "135°", "belakang"],
            title=title,
            ylabel="derajat" if key != "watt" else "W",
            ylim=(0, 5) if key != "watt" else (0, 800),
        )
        ax.set_xlabel("arah datang gelombang")
    h, names = axs[0].get_legend_handles_labels()
    fig.legend(h, names, loc="lower center", ncol=4, bbox_to_anchor=(0.5, -0.07))
    fig.tight_layout(w_pad=2.5)
    save(fig, OUT / "gerak_kapal.png")


if __name__ == "__main__":
    for f in (seas, stability, speed, motions):
        f()
    print("saved in", OUT)
