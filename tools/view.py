#!/usr/bin/env python3
"""View IMU recordings: accelerations, rotation rates, and net rotation with detected turns.

  view.py              all recordings in data/, newest first
  view.py A.csv B.csv  only these files
  view.py --save DIR   write PNGs instead of opening a window

Left/right arrows switch recording. Zooming in time applies to all plots.
The turn thresholds are at the top of turns.py.
"""
import argparse
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

import turns

DATA = Path(__file__).resolve().parent.parent / "data"
COLORS = ("#0072B2", "#D55E00", "#009E73")  # x, y, z; colour-blind safe


def draw_turns(axes, d):
    ax = axes[2]
    ax.clear()
    acc = np.stack([d[f"a{i}_g"] for i in "xyz"], axis=1)
    gyr = np.stack([d[f"g{i}_dps"] for i in "xyz"], axis=1)
    tc, net, vertical = turns.net_rotation(d["t_s"], acc, gyr)
    ax.plot(tc, net, color="0.65", lw=1, label="other axis")
    ax.plot(tc, np.where(vertical >= turns.MIN_VERTICAL, net, np.nan), color="#CC79A7", lw=2.5,
            label="about vertical")
    ax.axhline(turns.MIN_ANGLE, color="0.3", lw=0.8, ls="--", label=f"threshold {turns.MIN_ANGLE:.0f}°")
    ax.set_ylim(0, 190)
    ax.set_yticks(range(0, 181, 45))
    ax.set_ylabel(f"Net rotation\nover {turns.WINDOW_S:g} s (°)")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", ncols=3)
    found = turns.find_turns(tc, net, vertical)
    for i, t in enumerate(found, 1):
        for a in axes:
            a.axvline(t, color="k", lw=1.2, ls=":")
        ax.annotate(f" turn {i}", (t, 8))
    return len(found)


def draw(fig, axes, path, position=""):
    d = np.genfromtxt(path, delimiter=",", names=True, ndmin=1)
    for ax, prefix, unit, label in ((axes[0], "a", "g", "Acceleration (g)"),
                                    (axes[1], "g", "dps", "Rotation rate (°/s)")):
        ax.clear()
        for axis, color in zip("xyz", COLORS):
            ax.plot(d["t_s"], d[f"{prefix}{axis}_{unit}"], color=color, lw=1, label=axis.upper())
        ax.axhline(0, color="0.6", lw=0.6, zorder=0)
        ax.set_ylabel(label)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", ncols=3)
    found = draw_turns(axes, d)
    axes[2].set_xlabel("Time (s)")
    if len(d):
        axes[1].set_xlim(d["t_s"][0], max(d["t_s"][-1], d["t_s"][0] + 0.1))
    fig.suptitle(f"{path.stem}: {found} turn{'' if found == 1 else 's'} detected{position}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*", type=Path)
    ap.add_argument("--save", type=Path, metavar="DIR")
    a = ap.parse_args()
    files = a.files or sorted(DATA.glob("*.csv"), reverse=True)
    if not files:
        sys.exit(f"error: no CSV files in {DATA}")

    if a.save:
        plt.switch_backend("Agg")
    else:  # the arrow keys are ours, not the toolbar's view history
        for key in ("keymap.back", "keymap.forward"):
            plt.rcParams[key] = [k for k in plt.rcParams[key] if k not in ("left", "right")]
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(13, 10), layout="constrained")

    if a.save:
        a.save.mkdir(parents=True, exist_ok=True)
        for f in files:
            draw(fig, axes, f)
            fig.savefig(a.save / f"{f.stem}.png", dpi=110)
            print(a.save / f"{f.stem}.png")
        return

    current = 0

    def show(step=0):
        nonlocal current
        current = (current + step) % len(files)
        draw(fig, axes, files[current], f"   ({current + 1}/{len(files)}, ←/→ to switch)")
        if fig.canvas.toolbar:
            fig.canvas.toolbar.update()  # Home now means this recording's full view
        fig.canvas.draw_idle()

    fig.canvas.mpl_connect("key_press_event",
                           lambda e: show({"left": -1, "right": 1}[e.key]) if e.key in ("left", "right") else None)
    show()
    plt.show()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as e:
        sys.exit(f"error: {e}")
