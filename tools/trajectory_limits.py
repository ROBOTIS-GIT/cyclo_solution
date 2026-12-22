#!/usr/bin/env python3
"""Which limit (jerk, acceleration, velocity) bounds each executed trajectory (read-only, offline).

Reads /demo_manager/planned_trajectory from a bag, names each trajectory from the
demo_manager log, and classifies the most-moving arm joint over time:
  jerk   |jerk| at the smoother cap (max_jerk * 0.5)
  accel  constant nonzero acceleration (acceleration limit plateau)
  cruise constant velocity (velocity limit, or a path-speed coast between LIN knots)
"""

import argparse
import glob
import os
import re

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory

# Older logs and bags use the old node name, handover_demo.
TOPICS = ["/demo_manager/planned_trajectory", "/handover_demo/planned_trajectory"]
STEP = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[(?:demo_manager|handover_demo)\]: Step (\w+) done in ([\d.]+) s")
JERK_MARGIN = 0.5  # trajectory_smoother.cpp: Ruckig max_jerk = limit * 0.5


def read_trajectories(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    out = []
    while reader.has_next():
        _, data, stamp = reader.read_next()
        out.append((stamp * 1e-9, deserialize_message(data, JointTrajectory)))
    return out


def read_steps(log):
    steps = []
    with open(log) as handle:
        for line in handle:
            match = STEP.search(line)
            if match:
                steps.append((match[2], float(match[1])))
    return steps


def load_limits(path):
    data = yaml.safe_load(open(path))["joint_limits"]
    return {name: (v.get("max_velocity"), v.get("max_acceleration"), v.get("max_jerk"))
            for name, v in data.items()}


def seconds(duration):
    return duration.sec + duration.nanosec * 1e-9


def analyze(msg, limits):
    times = [seconds(p.time_from_start) for p in msg.points]
    arm = [j for j, name in enumerate(msg.joint_names) if name.startswith("arm_")]
    if not arm or len(times) < 3 or not msg.points[0].accelerations:
        return None
    travel = {j: sum(abs(msg.points[k].positions[j] - msg.points[k - 1].positions[j])
                     for k in range(1, len(times))) for j in arm}
    j = max(travel, key=travel.get)
    name = msg.joint_names[j]
    v_lim, a_lim, j_lim = limits[name]
    jerk_cap = j_lim * JERK_MARGIN
    v = [p.velocities[j] for p in msg.points]
    a = [p.accelerations[j] for p in msg.points]
    jerk = [0.0] + [(a[k] - a[k - 1]) / (times[k] - times[k - 1]) for k in range(1, len(times))]
    v_peak, a_peak, j_peak = max(map(abs, v)), max(map(abs, a)), max(map(abs, jerk))
    share = {"jerk": 0.0, "accel": 0.0, "cruise": 0.0, "other": 0.0}
    for k in range(1, len(times)):
        dt = times[k] - times[k - 1]
        if abs(jerk[k]) >= 0.9 * jerk_cap:
            share["jerk"] += dt
        elif abs(jerk[k]) < 0.05 * jerk_cap and abs(a[k]) > 0.05 * max(a_peak, 1e-9):
            share["accel"] += dt
        elif abs(jerk[k]) < 0.05 * jerk_cap and abs(v[k]) > 0.05 * max(v_peak, 1e-9):
            share["cruise"] += dt
        else:
            share["other"] += dt
    total = times[-1] - times[0]
    return {"joint": name.replace("arm_", ""), "duration": total, "travel": travel[j],
            "v": v_peak, "a": a_peak, "j": j_peak, "v_lim": v_lim, "a_lim": a_lim,
            "jerk_cap": jerk_cap, "share": {k: s / total * 100 for k, s in share.items()}}


def verdict(r):
    s = r["share"]
    if s["accel"] < 5 and s["cruise"] < 5:
        return "jerk-bound"
    bound = max(("jerk", "accel", "cruise"), key=lambda k: s[k])
    return {"jerk": "mostly jerk", "accel": "mostly accel", "cruise": "mostly velocity/path"}[bound]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="Bag directory (mcap) with " + TOPICS[0])
    parser.add_argument("--log", help="demo_manager_node log (default: newest in ~/.ros/log)")
    parser.add_argument("--limits", default="/root/ros2_ws/src/demo_1f/config/sg2_joint_limits.yaml")
    args = parser.parse_args()
    log = args.log or max(glob.glob(os.path.expanduser("~/.ros/log/*demo*_node_*.log")),
                          key=os.path.getmtime)
    limits = load_limits(args.limits)
    steps = read_steps(log)
    print("| # | steps | dur s | joint | travel rad | peak v (% of max_velocity) | peak a (% of max_accel) "
          "| peak jerk (% of cap) | time jerk / accel / cruise / other % | verdict |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for index, (stamp, msg) in enumerate(read_trajectories(args.bag), 1):
        r = analyze(msg, limits)
        if r is None:
            continue
        names = [n for n, done in steps if stamp <= done <= stamp + r["duration"] + 1.0]
        s = r["share"]
        print(f"| {index} | {' + '.join(names) or '?'} | {r['duration']:.2f} | {r['joint']} | {r['travel']:.3f} "
              f"| {r['v']:.2f} ({r['v'] / r['v_lim'] * 100:.0f}%) | {r['a']:.2f} ({r['a'] / r['a_lim'] * 100:.0f}%) "
              f"| {r['j']:.2f} ({r['j'] / r['jerk_cap'] * 100:.0f}%) "
              f"| {s['jerk']:.0f} / {s['accel']:.0f} / {s['cruise']:.0f} / {s['other']:.0f} | {verdict(r)} |")
    print(f"\nlimits {args.limits}; jerk cap = max_jerk * {JERK_MARGIN}; log {log}")


if __name__ == "__main__":
    main()
