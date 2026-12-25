"""Compares three controller settings from saved experiments.

Usage: ros2 run ball_balancer compare <folder>
The folder holds one experiment per sub-folder: slow_1, chosen_1, fast_1, slow_2, ...
"""
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# name in the file system: (label in the plot, colour, line style)
SETTINGS = {
    "slow": ("slow (1.5 rad/s)", "#1f5fa8", "--"),
    "chosen": ("chosen (3 rad/s)", "#111111", "-"),
    "fast": ("fast (6 rad/s)", "#d1621b", ":"),
}
MEASURES = ["settling (s)", "push deviation (mm)", "push recovery (s)", "circle error (mm)", "eight error (mm)"]


def load(folder):
    """Return time and the distance between the ball and the target (mm)."""
    d = np.genfromtxt(os.path.join(folder, "data.csv"), delimiter=",", names=True)
    return d["t"], 1000 * np.hypot(d["true_x"] - d["target_x"], d["true_y"] - d["target_y"])


def measures(t, e):
    def last_time_outside(start, end, band=10.0):
        s = (t >= start) & (t < end)
        out = np.nonzero(e[s] > band)[0]
        last = float(t[s][out[-1]] - start) if len(out) else 0.0
        return last if last < end - start - 2 else math.nan      # nan: it never settled

    def rms(start, end):
        return math.sqrt(np.mean(e[(t >= start) & (t < end)] ** 2))

    return [last_time_outside(0, 8), float(e[(t >= 8) & (t < 16)].max()),
            last_time_outside(8, 16), rms(22, 34), rms(40, 52)]


def main():
    root = sys.argv[1]
    rows, curves = [], {}
    for name in SETTINGS:
        runs = [load(f) for f in sorted(glob.glob(os.path.join(root, name + "_[0-9]*"))) if os.path.isfile(os.path.join(f, "data.csv"))]
        if not runs:
            continue
        curves[name] = runs
        values = np.array([measures(t, e) for t, e in runs])
        for v in values.T:
            if np.isnan(v).any():
                v[:] = math.nan
        rows.append([name, len(runs), *values.mean(axis=0).round(2), *(values.max(axis=0) - values.min(axis=0)).round(2)])
    with open(os.path.join(root, "comparison.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["setting", "runs", *MEASURES, *["range of " + m for m in MEASURES]])
        w.writerows(rows)
    for r in rows:
        print(f"\n{r[0]}, {r[1]} run(s)")
        for m, v, s in zip(MEASURES, r[2:7], r[7:]):
            print(f"  {m:22s} " + ("does not settle" if math.isnan(v) else f"{v:7.2f}  (range {s:.2f})"))
    draw(curves, os.path.join(root, "comparison.png"))


def draw(curves, path):
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9, "legend.fontsize": 8,
                         "xtick.labelsize": 8, "ytick.labelsize": 8, "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(1, 3, figsize=(7.1, 2.9))
    spans = [("From the start to the center", 0, 5), ("After the push", 8, 12), ("Circle, one lap", 22, 28)]
    for ax, (title, a, b) in zip(axes, spans):
        for name, runs in curves.items():
            label, colour, style = SETTINGS[name]
            for i, (t, e) in enumerate(runs):
                s = (t >= a) & (t <= b)
                ax.plot(t[s] - a, e[s] / 10, color=colour, ls=style, lw=1.3, label=label if i == 0 else None)
        ax.set(title=title, xlabel="time (s)")
        ax.set_ylim(bottom=-0.3)
    axes[0].set_ylabel("distance to the target (cm)")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="lower center", ncol=3, frameon=False)
    fig.tight_layout(rect=(0, 0.09, 1, 1))
    fig.savefig(path, dpi=250)
    return fig


if __name__ == "__main__":
    main()
