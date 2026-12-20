#!/usr/bin/env python3
"""Charts of the tests for docs/images: tracks of the Gazebo scenarios, clearances of the random
encounters, how many cameras are needed. Leaves out what has not been run yet.
"""

import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [
    str(ROOT / "analysis"), str(ROOT / "ros2_ws" / "src" / "jaladhi_gazebo" / "scripts")
]
import scenarios  # noqa: E402
from chart_style import AQUA, BLUE, GRAY, INK, INK2, ORANGE, dot, limit, plt, save  # noqa: E402

RES, OUT = HERE / "results", ROOT / "docs" / "images"
TITLE = {
    "paper": "Track of the paper, 4 times as large",
    "head_on": "Rule 14: head-on",
    "crossing_right": "Rule 15: crossing from the right",
    "crossing_left_yields": "Rule 17: from the left, gives way",
    "crossing_left_stubborn": "Rule 17b: from the left, does not give way",
    "overtaking": "Rule 13: overtaking",
    "overtaken": "Rule 13: being overtaken",
    "survey": "Survey in busy traffic",
}


def free_place(at, lines, span):
    """Where a short label near `at` keeps clear of all lines."""
    p = np.vstack(
        [
            np.column_stack(
                [
                    np.interp(np.linspace(0, len(q) - 1, 400), np.arange(len(q)), q[:, k])
                    for k in (0, 1)
                ]
            )
            for q in lines
        ]
    )
    half, best = np.array([0.048, 0.018]) * span, (-np.inf, at)
    for r in (0.05, 0.07, 0.1, 0.14, 0.18):
        for w in np.radians(np.arange(0, 360, 15)):
            c = at + r * span * np.array([np.cos(w), np.sin(w)])
            room = np.hypot(*np.maximum(np.abs(p - c) - half, 0).T).min() / span
            best = max(best, (min(room, 0.02) - 0.1 * r, tuple(c)))
    return best[1]


def tracks():
    names = [n for n in TITLE if (RES / f"gazebo_{n}.npz").exists()]
    if not names:
        return
    rows = (len(names) + 1) // 2
    fig, axs = plt.subplots(rows, 2, figsize=(11, 3.3 * rows), layout="constrained")
    for ax, name in zip(axs.flat, names):
        q, d = scenarios.SCENARIOS[name], np.load(RES / f"gazebo_{name}.npz", allow_pickle=True)
        a, craft = d["log"], d["crafts"]
        route = np.array([q["start"][:2], *q["route"]])
        ax.plot(*route.T, color=GRAY, lw=1.2, ls=(0, (4, 3)), zorder=1)
        ax.plot(*route[1:].T, "s", ms=5, color=GRAY, zorder=1)
        colors, worst, lines = iter([ORANGE, AQUA, "#8a63d2"]), None, [route, a[:, 1:3]]
        for k, c in enumerate(q["crafts"]):
            x, y = craft[:, k, 0], craft[:, k, 1]
            j = int(np.argmin(a[:, 8 + k]))
            if c.get("speed", 0) > 0:
                col = next(colors)
                ax.plot(x, y, color=col)
                for t in range(0, int(a[-1, 0]), 20):
                    i = int(np.argmin(abs(a[:, 0] - t)))
                    ax.plot(x[i], y[i], "o", ms=4, color=col)
            else:
                col = INK2
                ax.plot(x[j], y[j], "D", ms=6, color=col, mec="white", zorder=4)
            ax.plot([a[j, 1], x[j]], [a[j, 2], y[j]], color=INK, lw=1, zorder=3)
            lines += [
                np.column_stack([x, y]) if c.get("speed", 0) > 0 else np.array([[x[j], y[j]]] * 2),
                np.array([[a[j, 1], a[j, 2]], [x[j], y[j]]]),
            ]
            if worst is None or a[j, 8 + k] < worst[0]:
                worst = (a[j, 8 + k], (a[j, 1] + x[j]) / 2, (a[j, 2] + y[j]) / 2)
        ax.plot(a[:, 1], a[:, 2], color=BLUE, zorder=2)
        for t in range(0, int(a[-1, 0]), 20):
            i = int(np.argmin(abs(a[:, 0] - t)))
            ax.plot(a[i, 1], a[i, 2], "o", ms=4, color=BLUE)
        dot(ax, a[0, 1], a[0, 2], BLUE)
        near = np.vstack([a[:, 1:3], route])
        lo, hi = near.min(0) - 18, near.max(0) + 18
        ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), title=TITLE[name])
        ax.set_aspect("equal", adjustable="datalim")
        if worst:
            ax.text(
                *free_place(
                    np.array(worst[1:]), lines, max(hi[0] - lo[0], 1.95 * (hi[1] - lo[1]))
                ),
                f"{worst[0]:.1f} m",
                color=INK,
                fontsize=9,
                ha="center",
                va="center",
                zorder=5,
            )
    for ax in list(axs.flat)[len(names):]:
        ax.axis("off")
    fig.supxlabel("east (m)", color=INK2, fontsize=10)
    fig.supylabel("north (m)", color=INK2, fontsize=10)
    h = [
        plt.Line2D([], [], color=BLUE, marker="o", ms=4),
        plt.Line2D([], [], color=ORANGE, marker="o", ms=4),
        plt.Line2D([], [], color=INK2, marker="D", ls=""),
        plt.Line2D([], [], color=GRAY, ls=(0, (4, 3))),
        plt.Line2D([], [], color=INK, lw=1),
    ]
    fig.legend(
        h,
        [
            "Jaladhi, a dot every 20 s",
            "other vessels (one colour each)",
            "objects at rest",
            "requested route",
            "smallest distance between hulls",
        ],
        loc="lower left",
        bbox_to_anchor=(0.04, 1.0),
        ncol=5,
        fontsize=9,
    )
    save(fig, OUT / "gazebo_scenarios.png")


def encounters():
    rows = {}
    for n in ("random", "random_no_avoidance"):
        f = RES / f"{n}.json"
        if f.exists():
            rows[n] = np.sort(
                [
                    k["clearance"]
                    for q in json.loads(f.read_text())["cases"]
                    for k in q["crafts"]
                    if k["moving"]
                ]
            )
    if len(rows) < 2:
        return
    fig, ax = plt.subplots(figsize=(7.2, 4.0))
    for n, col, lab in (
        ("random", BLUE, "with avoidance"), ("random_no_avoidance", ORANGE, "without avoidance")
    ):
        x = rows[n]
        p = 100 * np.arange(1, len(x) + 1) / len(x)
        ax.step(np.r_[0, x], np.r_[0, p], where="post", color=col, label=lab)
    limit(ax, 5.0, "limit of the test 5 m", "x", 0.99, "left")
    ax.set(
        xlim=(0, 40),
        ylim=(0, 101),
        xlabel="smallest distance between hulls, moving vessels (m)",
        ylabel="% of the vessels below that distance",
        title=f"Random encounters on collision course ({len(rows['random'])} vessels)",
    )
    ax.legend(loc="lower right")
    save(fig, OUT / "random_encounters.png")


def cameras():
    f = RES / "camera_count.json"
    if not f.exists():
        return
    d = json.loads(f.read_text())
    label = {
        "1": "1 camera, ahead (as in the paper)",
        "3": "3 cameras, ahead and sides",
        "4": "4 cameras, astern as well",
        "5": "5 cameras, all around",
    }
    fig, ax = plt.subplots(figsize=(7.2, 0.62 * len(d) + 1.3))
    y = np.arange(len(d))[::-1]
    for i, n in zip(y, d):
        q = d[n]
        ax.barh(i, q["safe_percent"], height=0.5, color=BLUE)
        ax.annotate(
            f"{q['safe_percent']:.1f} % safe, {q['collisions']} collision"
            + "s" * (q["collisions"] != 1),
            (q["safe_percent"], i),
            xytext=(-8, 0),
            textcoords="offset points",
            ha="right",
            va="center",
            color="white",
            fontsize=9,
        )
    ax.set_yticks(y, [label[n] for n in d], color=INK)
    ax.grid(axis="y", visible=False)
    ax.set(
        xlim=(0, 100),
        xlabel=f"% of {next(iter(d.values()))['cases']} random encounters with a safe distance",
        title="How many cameras are needed? (the LiDAR is always on)",
    )
    save(fig, OUT / "camera_count.png")


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    tracks()
    encounters()
    cameras()
