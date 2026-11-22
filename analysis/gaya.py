"""Look of all charts of the project (light surface, static PNG)."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter, ScalarFormatter  # noqa: E402

SURFACE, INK, INK2, GRID = "#ffffff", "#191919", "#666666", "#e4e4e4"
BLUE, ORANGE, AQUA, GRAY = "#257de0", "#f47230", "#00b894", "#b5b5b5"
RAMP = ["#84b9f3", "#338ced", "#1b64be", "#0e3d7e"]  # ordered classes, calm to rough
GOOD, BAD = "#0aac23", "#dc3c3d"

plt.rcParams.update(
    {
        "figure.facecolor": SURFACE,
        "axes.facecolor": SURFACE,
        "savefig.facecolor": SURFACE,
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "text.color": INK,
        "axes.labelcolor": INK2,
        "axes.edgecolor": GRID,
        "axes.linewidth": 1,
        "xtick.color": INK2,
        "ytick.color": INK2,
        "xtick.major.size": 0,
        "ytick.major.size": 0,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 1,
        "axes.axisbelow": True,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.spines.left": False,
        "lines.linewidth": 2,
        "lines.solid_capstyle": "round",
        "legend.frameon": False,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.titlepad": 12,
    }
)


def limit(ax, value, text, axis="y", at=0.99, side="right", dy=3):
    """Dashed reference line with its name and number."""
    if axis == "y":
        ax.axhline(value, color=INK2, lw=1.5, ls=(0, (6, 4)), zorder=1.5)
        ax.annotate(
            text,
            (at, value),
            xycoords=("axes fraction", "data"),
            xytext=(0, dy),
            textcoords="offset points",
            ha=side,
            va="bottom" if dy > 0 else "top",
            color=INK2,
            fontsize=9,
        )
    else:
        ax.axvline(value, color=INK2, lw=1.5, ls=(0, (6, 4)), zorder=1.5)
        ax.annotate(
            text,
            (value, at),
            xycoords=("data", "axes fraction"),
            xytext=(5 if side == "left" else -5, 0),
            textcoords="offset points",
            ha=side,
            va="top",
            color=INK2,
            fontsize=9,
        )


def dot(ax, x, y, color, size=8):
    ax.plot([x], [y], "o", ms=size, color=color, mec=SURFACE, mew=2, zorder=5, clip_on=False)


def save(fig, path):
    for ax in fig.axes:  # decimal comma on every numeric axis
        for a in (ax.xaxis, ax.yaxis):
            if isinstance(a.get_major_formatter(), ScalarFormatter):
                a.set_major_formatter(
                    FuncFormatter(lambda v, _: f"{v:g}".replace(".", ",").replace("-", "\u2212"))
                )
    fig.savefig(path, dpi=150, bbox_inches="tight", pad_inches=0.2)
    plt.close(fig)
