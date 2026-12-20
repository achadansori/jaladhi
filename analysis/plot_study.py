"""Charts of the design study: results.json to docs/images/*.png."""

import json
import pathlib

import numpy as np

from chart_style import BLUE, INK, ORANGE, RAMP, dot, limit, plt, save
from design_study import CRUISE, table
from simulation import sea_state

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE.parent / "docs" / "images"
OUT.mkdir(parents=True, exist_ok=True)
d = json.loads((HERE / "results.json").read_text())
NAMES = [n for n in sea_state.SEA_STATES if n != "flat"]


def seas():
    fig, ax = plt.subplots(figsize=(7.2, 4.0))
    for name, col, lab, at in (
        ("wave_madura", BLUE, "Madura Strait", 0.52), ("wave_java", ORANGE, "Java Sea", 1.36)
    ):
        h = np.sort(table(name)[:, 0])
        p = np.arange(1, len(h) + 1) / len(h) * 100
        ax.plot(h[::20], p[::20], color=col, label=lab)
        ax.annotate(
            lab, (at, np.interp(at, h, p)), xytext=(8, -10), textcoords="offset points", color=INK
        )
    limit(ax, sea_state.SEA_STATES["java_rough"][1], "design limit Hs 1.08 m", "x", 0.30, "left")
    ax.set(
        xlim=(0, 2.4),
        ylim=(0, 101),
        xlabel="significant wave height Hs (m)",
        ylabel="% of the time below that height",
        title="Waves 2024-2025, hourly (Open-Meteo)",
    )
    ax.legend(loc="lower right")
    save(fig, OUT / "sea_states.png")


def stability():
    s = d["stability"]
    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    ax.plot(s["heel"], np.array(s["gz"]) * 100, color=BLUE)
    dot(ax, s["gz_max_at"], s["gz_max"] * 100, BLUE)
    ax.annotate(
        f"largest {s['gz_max'] * 100:.1f} cm at {s['gz_max_at']:.0f}°",
        (s["gz_max_at"], s["gz_max"] * 100),
        xytext=(8, 4),
        textcoords="offset points",
    )
    worst = max(r["roll_max"] for r in d["seakeeping"])
    limit(ax, worst, f"largest roll in\nthe simulation {worst:.0f}°", "x", 0.22, "left")
    dot(ax, s["vanishing"], 0, BLUE)
    ax.annotate(
        f"capsizes beyond {s['vanishing']:.0f}°",
        (s["vanishing"], 0),
        xytext=(-6, 10),
        textcoords="offset points",
    )
    ax.set(
        xlim=(0, 80),
        ylim=(-12, 33),
        xlabel="heel angle (degrees)",
        ylabel="righting lever GZ (cm)",
        title="Stability: righting lever against heel angle",
    )
    save(fig, OUT / "stability.png")


def speed():
    s = d["speed"]
    fig, axs = plt.subplots(1, 2, figsize=(9.6, 3.7))
    u = np.array(s["speed"])
    for ax, y, unit, title, k in (
        (axs[0], s["watt"], "thruster power (W)", "Power in calm water", "watt"),
        (axs[1], s["hours"], "hours until 20 % battery", "Endurance", "hours"),
    ):
        ax.plot(u, y, color=BLUE)
        v = s["at"][str(CRUISE)][k]
        dot(ax, CRUISE, v, BLUE)
        ax.annotate(
            f"{CRUISE} m/s: {v:.0f} W" if k == "watt" else f"{CRUISE} m/s: {v:.1f} h",
            (CRUISE, v),
            xytext=(-8, 8) if k == "watt" else (6, 8),
            textcoords="offset points",
            ha="right" if k == "watt" else "left",
        )
        ax.set(xlim=(0.6, 2.3), xlabel="speed (m/s)", ylabel=unit, title=title)
    axs[0].set_ylim(0, 1600)
    axs[1].set_ylim(0, 12)
    fig.tight_layout(w_pad=3)
    save(fig, OUT / "speed.png")


def motions():
    fig, axs = plt.subplots(1, 3, figsize=(12.4, 3.9))
    for ax, key, title in (
        (axs[0], "roll", "Roll, RMS"),
        (axs[1], "pitch", "Pitch, RMS"),
        (axs[2], "watt", "Thruster power at 1.5 m/s"),
    ):
        for n, col in zip(NAMES, RAMP):
            r = [q for q in d["seakeeping"] if q["sea"] == n]
            place, height = sea_state.SEA_STATES[n][0].split(",")[0], sea_state.SEA_STATES[n][1]
            ax.plot(
                [q["heading"] for q in r],
                [q[key] for q in r],
                color=col,
                label=f"{place}, Hs {height:.2f} m",
            )
        ax.set(
            xticks=[0, 45, 90, 135, 180],
            xticklabels=["ahead", "45°", "beam", "135°", "astern"],
            title=title,
            ylabel="degrees" if key != "watt" else "W",
            ylim=(0, 5) if key != "watt" else (0, 800),
        )
        ax.set_xlabel("waves come from")
    h, names = axs[0].get_legend_handles_labels()
    fig.legend(h, names, loc="lower center", ncol=4, bbox_to_anchor=(0.5, -0.07))
    fig.tight_layout(w_pad=2.5)
    save(fig, OUT / "vessel_motion.png")


if __name__ == "__main__":
    for f in (seas, stability, speed, motions):
        f()
    print("saved in", OUT)
