"""Plot the demos: one PNG per demo, each with the same two main panels.

  Left:  the path seen from above (true path, raw positions, filter estimates)
  Right: how far each one is from the true position over time
  Demo 4 also gets a strip showing which motion the IMM believes in.

Usage (from the project folder, after running the demo programs):
    python demos/plot_demos.py
Reads build/demos/demoN_fixes.csv (+ demoN_track.csv), writes build/demos/demoN.png
"""
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt

DIR = Path("build/demos")
TRUTH, RAW, KALMAN, IMM = "#666666", "#f47230", "#257de0", "#00b894"
TEXT, MUTED = "#191919", "#e6e6e6"

# name: (title, turn start or None, show Kalman, show IMM, whose rejections to mark)
DEMOS = {
    "demo1": ("Demo 1: flying straight, no Kalman filter", None, False, False, None),
    "demo2": ("Demo 2: flying straight, with Kalman filter", None, True, False, "kf"),
    "demo3": ("Demo 3: gentle turn (1.5°/s from t = 5 s), with Kalman filter", 5, True, False, "kf"),
    "demo4": ("Demo 4: same turn, Kalman vs IMM", 5, True, True, "imm"),
}


def read(path):
    if not path.exists():
        return None
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    return {k: [r[k] for r in rows] for k in rows[0]}


def nums(d, key):
    return [float(x) for x in d[key]]


def errors(xs, ys, tx, ty):
    return [math.hypot(x - a, y - b) for x, y, a, b in zip(xs, ys, tx, ty)]


def rms(v):
    return (sum(x * x for x in v) / len(v)) ** 0.5


def style(ax, title, xlabel, ylabel):
    ax.set_title(title, fontsize=11, color=TEXT, loc="left")
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel(ylabel, fontsize=9)
    ax.grid(True, color=MUTED, linewidth=0.6)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(labelsize=8, colors="#666666")


def shade_turn(ax, start, end, label=True):
    ax.axvspan(start, end, color="#f2f2f2", zorder=0)
    if label:
        ax.text(end - 0.2, 0.97, "aircraft turning", transform=ax.get_xaxis_transform(),
                fontsize=9, color="#666666", va="top", ha="right")


def plot(name, title, turn_start, show_kf, show_imm, mark):
    fixes = read(DIR / f"{name}_fixes.csv")
    if fixes is None:
        print(f"skipped {name}: run its demo program first")
        return
    track = read(DIR / f"{name}_track.csv")

    t = nums(fixes, "t")
    raw_e, raw_n = nums(fixes, "raw_e"), nums(fixes, "raw_n")
    raw_err = errors(raw_e, raw_n, nums(fixes, "true_e"), nums(fixes, "true_n"))
    t_end = max(t) + 1

    fig = plt.figure(figsize=(14, 6.5))
    if show_imm:   # extra strip under the error panel for the model probabilities
        grid = fig.add_gridspec(2, 2, width_ratios=[1, 1.3], height_ratios=[3, 1])
        left = fig.add_subplot(grid[:, 0])
        right = fig.add_subplot(grid[0, 1])
        strip = fig.add_subplot(grid[1, 1], sharex=right)
    else:
        left, right = fig.subplots(1, 2, gridspec_kw={"width_ratios": [1, 1.3]})
    fig.suptitle(f"{title}   (simulated data, 10 m position noise)", fontsize=13, color=TEXT,
                 x=0.01, ha="left")

    # ---- Left: path from above -------------------------------------------
    path_t = track if track else fixes
    left.plot(nums(path_t, "true_e"), nums(path_t, "true_n"), "--", color=TRUTH, lw=1.5, label="true path")
    left.plot(raw_e, raw_n, "o-", color=RAW, lw=1.2, ms=5, mec="white", label="raw decoded positions")
    if show_kf:
        left.plot(nums(track, "kf_e"), nums(track, "kf_n"), "-", color=KALMAN, lw=2,
                  label="Kalman (straight only)")
    if show_imm:
        left.plot(nums(track, "imm_e"), nums(track, "imm_n"), "-", color=IMM, lw=2.5,
                  label="IMM (straight + turns)")
    if mark:
        who = "Kalman" if mark == "kf" else "IMM"
        for kind, marker in (("rejected", "x"), ("reset", "s")):
            idx = [i for i, d in enumerate(fixes[f"{mark}_decision"]) if d == kind]
            if idx:
                left.plot([raw_e[i] for i in idx], [raw_n[i] for i in idx], marker, color=TEXT, ms=8,
                          mew=1.5, mfc="none", label=f"{kind} by {who}")
    style(left, "Path seen from above (east axis stretched to show the differences)", "east (m)", "north (m)")
    if turn_start is None:
        left.set_xlim(-40, 40)
    left.legend(fontsize=8, frameon=False, loc="upper left")

    # ---- Right: error over time --------------------------------------------
    right.plot(t, raw_err, "o-", color=RAW, lw=1.2, ms=5, mec="white", label=f"raw: average {rms(raw_err):.0f} m")
    if track:
        kt = nums(track, "t")
        te, tn = nums(track, "true_e"), nums(track, "true_n")
        if show_kf:
            e = errors(nums(track, "kf_e"), nums(track, "kf_n"), te, tn)
            right.plot(kt, e, "-", color=KALMAN, lw=2, label=f"Kalman: average {rms(e):.0f} m")
        if show_imm:
            e = errors(nums(track, "imm_e"), nums(track, "imm_n"), te, tn)
            right.plot(kt, e, "-", color=IMM, lw=2.5, label=f"IMM: average {rms(e):.0f} m")
    if turn_start is not None:
        shade_turn(right, turn_start, t_end)
    style(right, "Distance from the true position", "" if show_imm else "time (s)", "error (m)")
    right.set_ylim(bottom=0)
    right.legend(fontsize=9, frameon=False, loc="upper left")

    # ---- Strip: what the IMM believes ------------------------------------------
    if show_imm:
        kt = nums(track, "t")
        p_turn_right = nums(track, "p_right")
        strip.plot(kt, p_turn_right, "-", color=IMM, lw=2)
        strip.fill_between(kt, p_turn_right, color=IMM, alpha=0.15)
        if turn_start is not None:
            shade_turn(strip, turn_start, t_end, label=False)
        style(strip, "IMM: probability the aircraft is turning right", "time (s)", "probability")
        strip.set_ylim(0, 1.05)
        plt.setp(right.get_xticklabels(), visible=False)

    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out = DIR / f"{name}.png"
    fig.savefig(out, dpi=110, facecolor="white")
    plt.close(fig)
    print("wrote", out)


if __name__ == "__main__":
    for name, settings in DEMOS.items():
        plot(name, *settings)
