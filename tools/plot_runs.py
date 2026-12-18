#!/usr/bin/env python3
"""Plot demo_run_logger.py CSVs into <dir>/plots/*.png (no ROS needed).

1_runs.png    d: step-time sum per run; l: time per cycle (one dot per run/cycle)
2_steps.png   mean step seconds: earliest setting vs the latest settings
3_limits.png  latest setting: share of each trajectory bound by jerk / accel / velocity
4_picks.png   menu 2 approach and lift seconds per pick
The earliest setting (baseline) and the latest two get colors; the ones between are gray.
"""

import argparse
import os
import sys
from collections import OrderedDict, defaultdict
from statistics import mean

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from summarize_runs import label, number, read  # noqa: E402

INK, MUTED, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
SLOTS = ["#257de0", "#f47230", "#00b894"]  # Reference palette slots 1-3 (all-pairs safe).
OLDER = "#a6a6a6"
SHARES = [("jerk_share", "jerk", SLOTS[0]), ("accel_share", "acceleration", SLOTS[1]),
          ("cruise_share", "velocity / path", SLOTS[2]), (None, "other", "#d0d0d0")]


def style(ax, grid_axis="y"):
    if grid_axis == "y":  # x is a run / cycle / pick count.
        ax.xaxis.set_major_locator(MaxNLocator(integer=True))
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.grid(axis=grid_axis, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def title(ax, text, sub=""):
    ax.set_title(text, loc="left", color=INK, fontsize=11, pad=18 if sub else 8)
    if sub:  # Fixed offset in points so tall figures do not overlap the title.
        ax.annotate(sub, (0, 1), xycoords="axes fraction", xytext=(0, 4),
                    textcoords="offset points", color=MUTED, fontsize=8, va="bottom")


def highlighted(settings):
    return list(OrderedDict.fromkeys(settings[:1] + settings[-2:]))


def colors_for(settings):
    shown = highlighted(settings)
    return {s: (SLOTS[shown.index(s)] if s in shown else OLDER) for s in settings}


def legend(ax, settings, colors, extra=()):
    handles = [Line2D([], [], marker="o", linestyle="", color=colors[s], markersize=7, label=s)
               for s in settings if colors[s] != OLDER]
    if any(colors[s] == OLDER for s in settings):
        handles.insert(0, Line2D([], [], marker="o", linestyle="", color=OLDER, markersize=7,
                                 label="other settings"))
    handles += list(extra)
    ax.legend(handles=handles, frameon=False, fontsize=8, loc="upper left",
              bbox_to_anchor=(1.01, 1.0), labelcolor=INK)


def plot_runs(out, runs, steps, settings, colors):
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(11, 7.5))
    starts = [r for r in runs if r["command"] == "start"]
    # Only like-for-like runs: succeeded with the usual cell round count (an emptied basket or a
    # stop leaves fewer steps).
    counts = [r["rounds"] for r in starts if r["result"] == "SUCCEEDED"]
    usual = max(set(counts), key=counts.count) if counts else ""
    d_runs = [r for r in starts if r["result"] == "SUCCEEDED" and r["rounds"] == usual]
    for i, run in enumerate(d_runs):
        top.plot(i, number(run["steps_sum_s"]), marker="o", markersize=8, linestyle="",
                 color=colors[label(run)])
    style(top)
    title(top, "d: sum of step times per run (s)",
          f"succeeded d runs with {usual} cell rounds; {len(starts) - len(d_runs)} other d runs "
          "not shown (stopped or fewer rounds)")
    top.set_xlabel("d run #", color=MUTED, fontsize=8)
    # Backfilled loop cycles are one run each; rounds 0 = a cycle without the cell section.
    loop_runs = {r["run"]: label(r) for r in runs if r["command"] == "loop" and r["rounds"] != "0"}
    cycles = [s for s in steps if s["kind"] == "cycle" and s["run"] in loop_runs]
    for i, row in enumerate(cycles):
        bottom.plot(i, float(row["seconds"]), marker="o", markersize=8, linestyle="",
                    color=colors[loop_runs[row["run"]]])
    style(bottom)
    title(bottom, "l: time per cycle (s)", "one dot per completed loop cycle with cell rounds")
    bottom.set_xlabel("loop cycle #", color=MUTED, fontsize=8)
    for ax in (top, bottom):
        if not ax.lines:
            ax.text(0.5, 0.5, "no runs yet", transform=ax.transAxes, ha="center", color=MUTED)
    legend(top, settings, colors)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "1_runs.png"), dpi=130)
    plt.close(fig)


def plot_steps(out, runs, steps, settings, colors):
    ok = {r["run"]: label(r) for r in runs if r["result"] == "SUCCEEDED"}
    shown = highlighted(settings)
    seconds = defaultdict(lambda: defaultdict(list))
    order = []
    for row in steps:
        if row["kind"] == "step" and row["run"] in ok:
            seconds[row["step"]][ok[row["run"]]].append(float(row["seconds"]))
            if ok[row["run"]] == shown[-1] and row["step"] not in order:
                order.append(row["step"])
    order = order or list(seconds)
    if not order:
        return
    fig, ax = plt.subplots(figsize=(11, max(3.0, 0.16 * len(order) * len(shown) + 1.4)))
    height = 0.8 / len(shown)
    for k, setting in enumerate(shown):
        ys, xs = [], []
        for i, step in enumerate(order):
            values = seconds[step].get(setting)
            if values:
                ys.append(i + (k - (len(shown) - 1) / 2) * height)
                xs.append(mean(values))
        ax.barh(ys, xs, height=height, color=colors[setting], edgecolor="white", linewidth=1)
    if len(shown) > 1:  # One label per step: latest setting vs the earliest one.
        for i, step in enumerate(order):
            first, last = seconds[step].get(shown[0]), seconds[step].get(shown[-1])
            if first and last:
                y = i + (len(shown) - 1) / 2 * height
                ax.annotate(f"{(mean(last) / mean(first) - 1) * 100:+.0f}%", (mean(last), y),
                            xytext=(4, 0), textcoords="offset points", va="center",
                            fontsize=8, color=INK)
    ax.set_ylim(len(order) - 0.5, -0.5)
    ax.set_yticks(range(len(order)))
    ax.set_yticklabels(order, fontsize=8, color=INK)
    style(ax, "x")
    title(ax, "Mean step time by setting (s)",
          "successful runs only; label = latest setting vs earliest")
    legend(ax, shown, colors)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "2_steps.png"), dpi=130)
    plt.close(fig)


def plot_limits(out, runs, steps, settings):
    latest = {r["run"] for r in runs if label(r) == settings[-1]}
    shares = defaultdict(lambda: defaultdict(list))
    order = []
    for row in steps:
        if row["kind"] == "step" and row["run"] in latest and row["verdict"]:
            for key, _, _ in SHARES[:3]:
                shares[row["step"]][key].append(float(row[key]))
            if row["step"] not in order:
                order.append(row["step"])
    if not order:
        return
    fig, ax = plt.subplots(figsize=(11, max(2.5, 0.45 * len(order) + 1.2)))
    left = [0.0] * len(order)
    for key, name, color in SHARES:
        if key:
            widths = [mean(shares[s][key]) for s in order]
        else:
            widths = [max(0.0, 100 - l) for l in left]
        ax.barh(range(len(order)), widths, left=left, height=0.6, color=color,
                edgecolor="white", linewidth=2, label=name)
        left = [l + w for l, w in zip(left, widths)]
    ax.set_yticks(range(len(order)))
    ax.set_yticklabels(order, fontsize=8, color=INK)
    ax.invert_yaxis()
    ax.set_xlim(0, 100)
    style(ax, "x")
    title(ax, "What bounds each smoothed trajectory (% of its time)",
          f"latest setting {settings[-1]}; Pilz steps run by move_group are not published")
    ax.legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(1.01, 1.0),
              labelcolor=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "3_limits.png"), dpi=130)
    plt.close(fig)


def plot_picks(out, runs, picks, settings, colors):
    setting_of = {r["run"]: label(r) for r in runs}
    rows = [p for p in picks if p.get("result") == "ok" and p["run"] in setting_of]
    if not rows:
        return
    fig, axes = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
    for ax, key in zip(axes, ("approach", "lift")):
        for i, row in enumerate(rows):
            value = number(row.get(key))
            if value is not None:
                ax.plot(i, value, marker="o", markersize=8, linestyle="",
                        color=colors[setting_of[row["run"]]])
        style(ax)
        title(ax, f"Menu 2 {key} per pick (s)")
    axes[-1].set_xlabel("successful pick #", color=MUTED, fontsize=8)
    legend(axes[0], settings, colors)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "4_picks.png"), dpi=130)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dir", default="/root/demo_runs")
    args = parser.parse_args()
    runs = read(os.path.join(args.dir, "runs.csv"))
    if not runs:
        raise SystemExit("No runs in " + args.dir)
    steps = read(os.path.join(args.dir, "steps.csv"))
    picks = read(os.path.join(args.dir, "picks.csv"))
    settings = list(OrderedDict.fromkeys(label(r) for r in runs))
    colors = colors_for(settings)
    out = os.path.join(args.dir, "plots")
    os.makedirs(out, exist_ok=True)
    plot_runs(out, runs, steps, settings, colors)
    plot_steps(out, runs, steps, settings, colors)
    plot_limits(out, runs, steps, settings)
    plot_picks(out, runs, picks, settings, colors)
    print("plots in", out)


if __name__ == "__main__":
    main()
