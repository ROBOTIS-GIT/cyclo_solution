#!/usr/bin/env python3
"""Compare demo runs logged by demo_run_logger.py, grouped by speed settings (no ROS needed).

Prints markdown: runs per setting, then mean step seconds per setting with the change
from the first setting. Settings = override / arm max_acceleration, max_jerk / stopped_velocity / pick speed, accel.
"""

import argparse
import csv
import os
from collections import OrderedDict, defaultdict
from statistics import mean

SETTING = ("override", "arm_max_accel", "arm_max_jerk", "stopped_velocity", "pick_speed", "pick_accel")


def read(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def label(run):
    values = dict(run, arm_max_accel=run.get("arm_max_accel") or "3.0")  # Older CSVs: 3.0.
    return "ov{} a{} j{} sv{} p{}/{}".format(*(values.get(k, "") for k in SETTING))


def number(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default="/root/demo_runs")
    parser.add_argument("--command", default="", help="only start (d) or loop (l) runs")
    parser.add_argument("--all", action="store_true", help="include runs that did not succeed")
    parser.add_argument("--last", type=int, default=0, help="only the last N runs per setting")
    args = parser.parse_args()
    runs = [r for r in read(os.path.join(args.dir, "runs.csv"))
            if (not args.command or r["command"] == args.command)]
    groups = OrderedDict()
    for run in runs:
        groups.setdefault(label(run), []).append(run)

    print("| setting | runs | succeeded | rounds | steps sum s (mean) | total s (mean) |")
    print("|---|---|---|---|---|---|")
    chosen = {}
    for name, members in groups.items():
        ok = [r for r in members if r["result"] == "SUCCEEDED"]
        use = members if args.all else ok
        if args.last:
            use = use[-args.last:]
        chosen[name] = {r["run"] for r in use}
        sums = [x for x in (number(r["steps_sum_s"]) for r in use) if x is not None]
        totals = [x for x in (number(r["total_s"]) for r in use) if x is not None]
        rounds = sum(int(r["rounds"] or 0) for r in use)
        print(f"| {name} | {len(members)} | {len(ok)} | {rounds} | "
              f"{mean(sums):.1f} | {mean(totals):.1f} |" if sums and totals else
              f"| {name} | {len(members)} | {len(ok)} | {rounds} | - | - |")

    steps = defaultdict(lambda: defaultdict(list))  # step -> setting -> seconds
    order = []
    for row in read(os.path.join(args.dir, "steps.csv")):
        if row["kind"] != "step":
            continue
        for name, ids in chosen.items():
            if row["run"] in ids:
                steps[row["step"]][name].append(float(row["seconds"]))
                if row["step"] not in order:
                    order.append(row["step"])
    names = list(chosen)
    if not names or not order:
        return
    print()
    print("| step | " + " | ".join(f"{n} mean s (n)" for n in names) +
          (" | change vs first |" if len(names) > 1 else " |"))
    print("|---|" + "---|" * len(names) + ("---|" if len(names) > 1 else ""))
    for step in order:
        cells = []
        for name in names:
            values = steps[step].get(name, [])
            cells.append(f"{mean(values):.2f} ({len(values)})" if values else "-")
        base = steps[step].get(names[0], [])
        first = mean(base) if base else None
        change = ""
        if len(names) > 1:
            last = steps[step].get(names[-1], [])
            if first and last:
                change = f" {(mean(last) / first - 1) * 100:+.0f}% |"
            else:
                change = " - |"
        print(f"| {step} | " + " | ".join(cells) + (" |" + change if len(names) > 1 else " |"))

    picks = defaultdict(lambda: defaultdict(list))
    for row in read(os.path.join(args.dir, "picks.csv")):
        for name, ids in chosen.items():
            if row["run"] in ids and row.get("result") == "ok":
                for key in ("approach", "lift", "close", "total"):
                    value = number(row.get(key))
                    if value is not None:
                        picks[name][key].append(value)
    if picks:
        print()
        print("| menu 2 pick (ok) | " + " | ".join(names) + " |")
        print("|---|" + "---|" * len(names))
        for key in ("approach", "lift", "close", "total"):
            print(f"| {key} mean s | " + " | ".join(
                f"{mean(picks[n][key]):.2f} ({len(picks[n][key])})" if picks[n][key] else "-"
                for n in names) + " |")


if __name__ == "__main__":
    main()
