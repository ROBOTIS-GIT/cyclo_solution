#!/usr/bin/env python3
"""Score menu 8 pours in a bag: step times, stops, tilt, TCP accel, joint jerk (read-only, offline)."""

import argparse
import csv
import glob
import math
import os
import re

import numpy as np
import rosbag2_py
from builtin_interfaces.msg import Time
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rcl_interfaces.msg import Log
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

BASE, TCP = "base_link", "gripper_r_tcp"
JOINTS = [f"arm_r_joint{i}" for i in range(1, 8)]
RATE = 100.0  # Resample rate [Hz]
STEP_TEXT = re.compile(r"Step (pour_\w+) done in ([\d.]+) s")
# Older logs and bags use the old node name, handover_demo.
NODE_NAMES = ("demo_manager", "handover_demo")
STEP_LOG = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[(?:demo_manager|handover_demo)\]: Step (pour_\w+) done in ([\d.]+) s")
BASKET_TEXT = re.compile(r"cup pour: basket (\S+) (\S+) (\S+) yaw (\S+) deg")
BASKET_LOG = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[(?:demo_manager|handover_demo)\]: cup pour: basket")
MOVING_JOINT = 0.01  # rad/s
MOVING_TCP = 0.005  # m/s
MIN_STOP = 0.1  # s, shorter still spells are not counted as stops
UPRIGHT_DEG = 45.0  # Below this tilt the cup counts as upright (carry)


def open_reader(path, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return reader


def read_bag(path):
    # Pass 1: everything except /tf (the bulk of a long bag).
    reader = open_reader(path, ["/joint_states", "/rosout", "/tf_static"])
    buffer = Buffer(cache_time=Duration(seconds=3600))
    stamps, joints, steps, baskets = [], [], [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == "/tf_static":
            for transform in deserialize_message(data, TFMessage).transforms:
                buffer.set_transform_static(transform, "bag")
        elif topic == "/joint_states":
            msg = deserialize_message(data, JointState)
            positions = dict(zip(msg.name, msg.position))
            if all(name in positions for name in JOINTS):
                stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
                joints.append([positions[name] for name in JOINTS])
        elif topic == "/rosout":
            msg = deserialize_message(data, Log)
            t = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            match = STEP_TEXT.search(msg.msg)
            if msg.name in NODE_NAMES and match:
                steps.append((match[1], t - float(match[2]), t))
            match = BASKET_TEXT.search(msg.msg)
            if msg.name in NODE_NAMES and match:
                baskets.append((t, " ".join(match.groups())))
    order = np.argsort(stamps)
    return buffer, np.array(stamps)[order], np.array(joints)[order], steps, baskets


def load_tf(path, buffer, runs, margin=1.0):
    # Pass 2: /tf only inside each pour window (bag receive time).
    reader = open_reader(path, ["/tf"])
    for run in runs:
        begin, end = run[0][1] - margin, run[-1][2] + margin
        reader.seek(int(begin * 1e9))
        while reader.has_next():
            _, data, received = reader.read_next()
            if received > end * 1e9:
                break
            for transform in deserialize_message(data, TFMessage).transforms:
                buffer.set_transform(transform, "bag")


def read_logs(pattern, start, end):
    # Step spans and basket lines from demo_manager_node logs (bags without /rosout).
    steps, baskets = [], []
    for log in glob.glob(os.path.expanduser(pattern)):
        with open(log, errors="replace") as handle:
            for line in handle:
                match = STEP_LOG.search(line)
                if match and start <= float(match[1]) <= end + 1:
                    done = float(match[1])
                    steps.append((match[2], done - float(match[3]), done))
                    continue
                if BASKET_LOG.search(line):
                    t = float(BASKET_LOG.search(line)[1])
                    if start - 5 <= t <= end:
                        baskets.append((t, " ".join(BASKET_TEXT.search(line).groups())))
    return sorted(set(steps), key=lambda s: s[2]), sorted(set(baskets))


def split_runs(steps):
    # One run = pour_above ... pour_return.
    runs = []
    for step in sorted(steps, key=lambda s: s[2]):
        if step[0] == "pour_above" or not runs:
            runs.append([])
        runs[-1].append(step)
    return [run for run in runs if run[0][0] == "pour_above"]


def savgol(width, order, dt):
    # Least-squares polynomial derivative kernels (Savitzky-Golay) for d = 0..3.
    half = int(round(width / dt / 2))
    x = np.arange(-half, half + 1) * dt
    pinv = np.linalg.pinv(np.vander(x, order + 1, increasing=True))
    return [math.factorial(d) * pinv[d] for d in range(4)]


def derive(signal, kernel):
    half = len(kernel) // 2
    padded = np.pad(signal, (half, half), mode="edge")
    return np.correlate(padded, kernel, mode="valid")


def rotation(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tcp_samples(buffer, times):
    keep, positions, rotations = [], [], []
    for i, t in enumerate(times):
        stamp = Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        try:
            transform = buffer.lookup_transform(BASE, TCP, stamp).transform
        except Exception:  # Outside the TF cache.
            continue
        p, q = transform.translation, transform.rotation
        keep.append(i)
        positions.append((p.x, p.y, p.z))
        rotations.append(rotation((q.x, q.y, q.z, q.w)))
    return np.array(keep), np.array(positions), np.array(rotations)


def still_spells(moving, times):
    spells, begin = [], None
    for i, flag in enumerate(moving):
        if not flag and begin is None:
            begin = i
        elif flag and begin is not None:
            spells.append((times[begin], times[i - 1]))
            begin = None
    return [(a, b) for a, b in spells if b - a >= MIN_STOP]


def score(run, stamps, joints, buffer, width):
    start, end = run[0][1], run[-1][2]
    dt = 1.0 / RATE
    times = np.arange(start, end, dt)
    q = np.column_stack([np.interp(times, stamps, joints[:, j]) for j in range(len(JOINTS))])
    keep, p, rot = tcp_samples(buffer, times)
    if len(keep) < len(times) * 0.9:
        raise RuntimeError(f"TF covers only {len(keep)}/{len(times)} samples")
    times, q = times[keep], q[keep]
    kernels = savgol(width, 3, dt)
    qd = np.column_stack([derive(q[:, j], kernels[1]) for j in range(q.shape[1])])
    qddd = np.column_stack([derive(q[:, j], kernels[3]) for j in range(q.shape[1])])
    v = np.column_stack([derive(p[:, k], kernels[1]) for k in range(3)])
    a = np.column_stack([derive(p[:, k], kernels[2]) for k in range(3)])
    # Cup axis: assumed vertical at the run start, fixed in the TCP frame.
    axis = rot[0].T @ np.array([0.0, 0.0, 1.0])
    tilt = np.degrees(np.arccos(np.clip((rot @ axis)[:, 2], -1, 1)))
    tilt_rate = derive(tilt, kernels[1])
    speed = np.linalg.norm(v, axis=1)
    moving = (np.abs(qd).max(axis=1) > MOVING_JOINT) | (speed > MOVING_TCP)
    hold = [(b, e) for name, b, e in run if name == "pour_hold"]
    in_hold = lambda a_, b_: any(a_ < e and b_ > b for b, e in hold)  # noqa: E731
    first, last = np.argmax(moving), len(moving) - 1 - np.argmax(moving[::-1])
    stops = [s for s in still_spells(moving[first:last + 1], times[first:last + 1])
             if not in_hold(*s)]
    upright = (tilt < UPRIGHT_DEG) & moving
    jerk_sq = (qddd ** 2).sum(axis=1)
    metrics = {
        "total_s": end - start,
        "moving_s": float(moving.sum() * dt),
        "stops": len(stops),
        "stopped_s": sum(b - a for a, b in stops),
        "max_tilt_deg": float(tilt.max()),
        "tilt_up_peak_dps": float(tilt_rate.max()),
        "tilt_down_peak_dps": float(-tilt_rate.min()),
        "upright_acc_peak": float(np.linalg.norm(a[upright], axis=1).max()) if upright.any() else 0.0,
        "upright_hacc_peak": float(np.linalg.norm(a[upright][:, :2], axis=1).max()) if upright.any() else 0.0,
        "tcp_speed_peak": float(speed.max()),
        "joint_jerk_peak": float(np.abs(qddd).max()),
        "joint_jerk_int": float(jerk_sq.sum() * dt),
    }
    per_step = []
    for name, b, e in run:
        index = (times >= b) & (times <= e)
        if not index.any():
            continue
        per_step.append((name, e - b, moving[index].sum() * dt, tilt[index].max(),
                         np.abs(qddd[index]).max(), jerk_sq[index].sum() * dt))
    ends = {"start_q": q[0], "end_q": q[-1], "start_p": p[0], "end_p": p[-1]}
    return metrics, per_step, stops, ends


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", help="Bag directories (mcap)")
    parser.add_argument("--logs", default="~/.ros/log/*demo*_node_*.log",
                        help="demo_manager_node log glob, used when a bag has no /rosout")
    parser.add_argument("--width", type=float, default=0.15, help="Derivative window [s]")
    parser.add_argument("--csv", help="Append one row per run to this CSV")
    args = parser.parse_args()
    rows, poses = [], []
    for bag in args.bags:
        buffer, stamps, joints, steps, baskets = read_bag(bag)
        if len(stamps) == 0:
            print(f"{bag}: no /joint_states for {JOINTS[0]}..")
            continue
        if not steps:
            steps, baskets = read_logs(args.logs, stamps[0], stamps[-1])
        runs = split_runs(steps)
        if not runs:
            print(f"{bag}: no pour_above..pour_return steps found (rosout or logs)")
            continue
        load_tf(bag, buffer, runs)
        for number, run in enumerate(runs, 1):
            name = f"{os.path.basename(os.path.normpath(bag))}#{number}"
            try:
                metrics, per_step, stops, ends = score(run, stamps, joints, buffer, args.width)
            except RuntimeError as error:
                print(f"{name}: skipped, {error}")
                continue
            basket = [text for t, text in baskets if run[0][1] - 5 <= t <= run[-1][2]]
            print(f"\n== {name}  basket(x y z yaw)={basket[0] if basket else '?'}")
            print("step             wall_s  moving_s  max_tilt  jerk_peak  jerk_int")
            for step in per_step:
                print(f"{step[0]:15s} {step[1]:7.2f} {step[2]:9.2f} {step[3]:9.1f} "
                      f"{step[4]:10.1f} {step[5]:9.1f}")
            print("stops (not hold): " + (", ".join(
                f"{a - run[0][1]:.2f}-{b - run[0][1]:.2f} s" for a, b in stops) or "none"))
            for key, value in metrics.items():
                print(f"  {key:20s} {value:10.3f}")
            rows.append({"run": name, "basket": basket[0] if basket else "", **metrics})
            poses.append(ends)
    if len(poses) > 1:
        # Spread of the right arm over runs: menu 8 start (= menu 7 end) and end (= menu 9 start).
        print(f"\nspread over {len(poses)} runs (max - min)")
        for key, label in (("start", "start (menu 7 end)"), ("end", "end (menu 9 start)")):
            q = np.array([pose[key + "_q"] for pose in poses])
            p = np.array([pose[key + "_p"] for pose in poses])
            joint = (q.max(axis=0) - q.min(axis=0)) * 1000
            tcp = (p.max(axis=0) - p.min(axis=0)) * 1000
            print(f"  {label:20s} joints mrad " + " ".join(f"{v:5.1f}" for v in joint) +
                  f"   TCP mm x {tcp[0]:.1f} y {tcp[1]:.1f} z {tcp[2]:.1f}")
        gap = np.array([np.abs(pose["end_q"] - pose["start_q"]).max() for pose in poses]) * 1000
        print(f"  end vs own start     max joint gap mrad {gap.max():.1f} (mean {gap.mean():.1f})")
    if args.csv and rows:
        new = not os.path.exists(args.csv)
        with open(args.csv, "a", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            if new:
                writer.writeheader()
            writer.writerows(rows)
        print("appended", len(rows), "row(s) to", args.csv)


if __name__ == "__main__":
    main()
