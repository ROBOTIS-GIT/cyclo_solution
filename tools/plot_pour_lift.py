#!/usr/bin/env python3
"""Plot right-arm link heights, TCP speed and joints from a menu 8 bag (read-only, offline)."""

import argparse
import glob
import math
import os
import re

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import rosbag2_py  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from tf2_ros import Buffer  # noqa: E402

BASE = "base_link"
LINKS = ["gripper_r_tcp", "arm_r_link7", "arm_r_link4"]  # TCP, wrist, elbow
JOINTS = [f"arm_r_joint{i}" for i in range(1, 8)]
# Older logs and bags use the old node name, handover_demo.
STEP = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[(?:demo_manager|handover_demo)\]: Step (pour_\w+) done in ([\d.]+) s")
INK, MUTED, GRID = "#2b2b29", "#6f6e69", "#e4e3de"
LINK_COLORS = ["#2a78d6", "#eb6834", "#1baf7a"]
STEP_COLORS = {"pour_above": "#f1efe8", "pour_sweep": "#e3eefa", "pour_hold": "#f6f6f4",
               "pour_lift_mid": "#fbe3d6", "pour_lift": "#fdf0c4", "pour_return": "#e2f3ea"}


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    buffer = Buffer(cache_time=Duration(seconds=600))
    stamps, joints = [], {name: [] for name in JOINTS}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic in ("/tf", "/tf_static"):
            for transform in deserialize_message(data, TFMessage).transforms:
                if topic == "/tf_static":
                    buffer.set_transform_static(transform, "bag")
                else:
                    buffer.set_transform(transform, "bag")
        elif topic == "/joint_states":
            msg = deserialize_message(data, JointState)
            positions = dict(zip(msg.name, msg.position))
            if not all(name in positions for name in JOINTS):
                continue
            stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            for name in JOINTS:
                joints[name].append(positions[name])
    return buffer, stamps, joints


def link_heights(buffer, stamps):
    times, heights, tcp = [], {link: [] for link in LINKS}, []
    for t in stamps:
        stamp = Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        try:
            transforms = [buffer.lookup_transform(BASE, link, stamp).transform for link in LINKS]
        except Exception:  # Outside the TF cache at the bag edges.
            continue
        times.append(t)
        for link, transform in zip(LINKS, transforms):
            heights[link].append(transform.translation.z)
        p, q = transforms[0].translation, transforms[0].rotation  # LINKS[0] is the TCP.
        tcp.append(((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))
    return times, heights, tcp


def tcp_speeds(times, tcp, half=2):
    # Central differences over +-half samples (~20 ms at 100 Hz) to tame TF jitter.
    speed, vz, omega = [], [], []
    for i in range(len(times)):
        a, b = max(0, i - half), min(len(times) - 1, i + half)
        dt = times[b] - times[a]
        if dt <= 0:
            speed.append(0.0)
            vz.append(0.0)
            omega.append(0.0)
            continue
        (pa, qa), (pb, qb) = tcp[a], tcp[b]
        d = [pb[k] - pa[k] for k in range(3)]
        speed.append(math.sqrt(sum(x * x for x in d)) / dt)
        vz.append(d[2] / dt)
        dot = min(1.0, abs(sum(qa[k] * qb[k] for k in range(4))))
        omega.append(2 * math.acos(dot) / dt)
    return speed, vz, omega


def read_steps(log, start, end):
    steps = []
    with open(log) as handle:
        for line in handle:
            match = STEP.search(line)
            if not match:
                continue
            done, name, seconds = float(match[1]), match[2], float(match[3])
            if start <= done <= end + 1:
                steps.append((name, done - seconds, done))
    return steps


def style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.grid(color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)


def report_speeds(steps, times, speed, vz, omega):
    print("step            peak_speed_m/s  peak_up_m/s  peak_down_m/s  peak_omega_rad/s")
    for name, begin, done in steps:
        index = [i for i, t in enumerate(times) if begin <= t <= done]
        if not index:
            continue
        print(f"{name:15s} {max(speed[i] for i in index):14.3f} "
              f"{max(vz[i] for i in index):12.3f} {-min(vz[i] for i in index):14.3f} "
              f"{max(omega[i] for i in index):16.3f}")


def report(steps, times, heights):
    print("step            link            start_z   min_z   max_z  dip_below_start_mm")
    for name, begin, done in steps:
        index = [i for i, t in enumerate(times) if begin <= t <= done]
        if not index:
            continue
        for link in LINKS:
            values = [heights[link][i] for i in index]
            dip = max(0.0, values[0] - min(values)) * 1000
            print(f"{name:15s} {link:15s} {values[0]:7.3f} {min(values):7.3f} "
                  f"{max(values):7.3f} {dip:8.1f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="Bag directory (mcap)")
    parser.add_argument("--log", help="demo_manager_node log (default: newest in ~/.ros/log)")
    parser.add_argument("--out", help="PNG path (default: <bag>.png)")
    args = parser.parse_args()
    log = args.log or max(glob.glob(os.path.expanduser("~/.ros/log/*demo*_node_*.log")),
                          key=os.path.getmtime)
    buffer, stamps, joints = read_bag(args.bag)
    times, heights, tcp = link_heights(buffer, stamps)
    if not times:
        raise SystemExit("No TF samples for " + ", ".join(LINKS))
    t0 = times[0]
    steps = read_steps(log, t0, times[-1])
    report(steps, times, heights)
    speed, vz, omega = tcp_speeds(times, tcp)
    report_speeds(steps, times, speed, vz, omega)

    fig, (top, middle, bottom) = plt.subplots(3, 1, figsize=(12, 11), sharex=True)
    for ax in (top, middle, bottom):
        style(ax)
        for name, begin, done in steps:
            ax.axvspan(begin - t0, done - t0, color=STEP_COLORS.get(name, "#f4f4f2"), zorder=0)
    for name, begin, done in steps:
        top.text((begin + done) / 2 - t0, 1.01, name, transform=top.get_xaxis_transform(),
                 ha="center", fontsize=7, color=MUTED, rotation=20)
    x = [t - t0 for t in times]
    for link, color in zip(LINKS, LINK_COLORS):
        top.plot(x, heights[link], color=color, linewidth=1.6, label=link)
    top.set_ylabel("z in base_link [m]", color=INK, fontsize=9)
    top.legend(frameon=False, fontsize=8, loc="lower left")
    middle.axhline(0, color=MUTED, linewidth=0.6)
    middle.plot(x, speed, color="#2a78d6", linewidth=1.6, label="TCP speed |v| [m/s]")
    middle.plot(x, vz, color="#7d4fc4", linewidth=1.2, label="TCP v_z [m/s] (+ up)")
    middle.set_ylabel("TCP linear velocity [m/s]", color=INK, fontsize=9)
    middle.legend(frameon=False, fontsize=8, loc="upper left")
    angular = middle.twinx()
    angular.plot(x, omega, color="#eb6834", linewidth=1.0, alpha=0.8, label="TCP |omega| [rad/s]")
    angular.set_ylabel("TCP angular speed [rad/s]", color="#eb6834", fontsize=9)
    angular.tick_params(colors="#eb6834", labelsize=8)
    angular.spines["top"].set_visible(False)
    angular.legend(frameon=False, fontsize=8, loc="upper right")
    jx = [t - t0 for t in stamps]
    for name in JOINTS:
        bottom.plot(jx, joints[name], linewidth=1.2, label=name.replace("arm_r_", ""))
    bottom.set_ylabel("joint [rad]", color=INK, fontsize=9)
    bottom.set_xlabel("time from bag start [s]", color=INK, fontsize=9)
    bottom.legend(frameon=False, fontsize=8, ncol=7, loc="lower left")
    fig.suptitle(os.path.basename(os.path.normpath(args.bag)), color=INK, fontsize=11)
    fig.tight_layout()
    out = args.out or os.path.normpath(args.bag) + ".png"
    fig.savefig(out, dpi=130)
    print("saved", out)


if __name__ == "__main__":
    main()
