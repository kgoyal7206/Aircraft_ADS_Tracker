"""Plot adsb_kalman_demo output: true path vs raw decoded path vs Kalman path.

Usage:  python scripts/plot_kalman_demo.py
Reads build/kalman_demo/straight.csv and turn.csv, writes build/kalman_demo/paths.png
"""
import csv
from pathlib import Path

import matplotlib.pyplot as plt

DIR = Path("build/kalman_demo")
TRUTH, RAW, KALMAN, TEXT = "#666666", "#f47230", "#257de0", "#191919"


def read(name):
    with open(DIR / f"{name}.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def rms(xs, ys, tx, ty):
    sq = [(x - a) ** 2 + (y - b) ** 2 for x, y, a, b in zip(xs, ys, tx, ty)]
    return (sum(sq) / len(sq)) ** 0.5


def panel(ax, name, title):
    d = read(name)
    raw_err = rms(d["raw_e"], d["raw_n"], d["true_e"], d["true_n"])
    kf_err = rms(d["kf_e"], d["kf_n"], d["true_e"], d["true_n"])

    ax.plot(d["true_e"], d["true_n"], "--", color=TRUTH, linewidth=1.5, label="true path")
    ax.plot(d["raw_e"], d["raw_n"], "o-", color=RAW, linewidth=1.5, markersize=5,
            markeredgecolor="white", label=f"raw, no filter (error {raw_err:.0f} m)")
    ax.plot(d["kf_e"], d["kf_n"], "-", color=KALMAN, linewidth=2,
            label=f"kalman estimate (error {kf_err:.0f} m)")

    rej = [i for i, r in enumerate(d["rejected"]) if r]
    if rej:
        ax.plot([d["raw_e"][i] for i in rej], [d["raw_n"][i] for i in rej], "x", color=TEXT,
                markersize=8, markeredgewidth=1.5, label=f"rejected by kalman gate ({len(rej)})")

    ax.set_title(title, fontsize=11, color=TEXT, loc="left")
    ax.set_xlabel("east (m)", fontsize=9)
    ax.set_ylabel("north (m)", fontsize=9)
    ax.grid(True, color="#e6e6e6", linewidth=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(fontsize=8, frameon=False, loc="upper left")


def main():
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 6))
    fig.suptitle("Aircraft path with and without the Kalman filter   (simulated, 10 m noise)",
                 fontsize=12, color=TEXT, x=0.01, ha="left")
    panel(a1, "straight", "Flying straight north\n")
    panel(a2, "turn", "Turning right at 3°/s\n")
    a2.set_aspect("equal", adjustable="datalim")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    out = DIR / "paths.png"
    fig.savefig(out, dpi=110, facecolor="white")
    print("wrote", out)


if __name__ == "__main__":
    main()
