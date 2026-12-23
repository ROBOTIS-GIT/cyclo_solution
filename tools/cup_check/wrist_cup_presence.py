#!/usr/bin/env python3
"""Offline: where is the cup, judged from the left wrist depth near its saved spot?

Read-only bag analysis, publishes nothing. The saved cup (latest valid wrist_left_init) is a
tapered cup model ray-cast into the wrist depth camera. Pixels: match (|meas-exp| <= tol),
nearer (occluded, ignored), farther (cup missing). A grid search over xy offsets (+-range) finds
the best-fitting cup position: score = match - farther, over all cup pixels and over the rim
ring only (top 20 mm, robust to the held cell).
Usage (inside the demo container):
  python3 wrist_cup_presence.py /root/wrist_approach_view --out /root/wrist_cup_presence_v2
"""
import argparse
import csv
import os
import time

import cv2
import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer

PREFIX = "/camera_left/camera_left"
DEPTH, INFO, COLOR = PREFIX + "/depth/image_rect_raw", PREFIX + "/depth/camera_info", \
    PREFIX + "/color/image_rect_raw"
WRIST = "/perception/wrist_cup"
HEIGHT, R_TOP, R_BOT, WALL, FLOOR, RING = 0.135, 0.0425, 0.0375, 0.005, 0.008, 0.02


def reader(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic]))


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def lookup(tf, target, source, t):
    tr = tf.lookup_transform(target, source, Time(nanoseconds=int(t * 1e9)))
    p = tr.transform.translation
    return quat_matrix(tr.transform.rotation), np.array([p.x, p.y, p.z])


def cone_roots(o, d, c, r_bot, r_top, z_bot):
    # Ray o + t d vs vertical cone r(z) = r_bot + k (z - z_bot); t is camera depth (d_cam.z = 1).
    k = (r_top - r_bot) / HEIGHT
    ox, oy = o[0] - c[0], o[1] - c[1]
    A = r_bot + k * (o[2] - z_bot)
    B = k * d[:, 2]
    a = d[:, 0] ** 2 + d[:, 1] ** 2 - B * B
    b = 2 * (ox * d[:, 0] + oy * d[:, 1] - A * B)
    q = ox * ox + oy * oy - A * A
    root = np.sqrt(np.where(b * b - 4 * a * q >= 0, b * b - 4 * a * q, np.nan))
    return (-b - root) / (2 * a), (-b + root) / (2 * a)


def expected_depth(o, d, rim):
    """Expected depth (m) and hit height above the cup bottom; NaN where the ray misses."""
    z_rim, z_bot = rim[2], rim[2] - HEIGHT
    with np.errstate(invalid="ignore", divide="ignore"):
        t1, _ = cone_roots(o, d, rim, R_BOT, R_TOP, z_bot)
        z1 = o[2] + t1 * d[:, 2]
        side = (t1 > 0) & (z1 >= z_bot) & (z1 <= z_rim)
        t_top = (z_rim - o[2]) / d[:, 2]
        r_top = np.hypot(o[0] + t_top * d[:, 0] - rim[0], o[1] + t_top * d[:, 1] - rim[1])
        top = (d[:, 2] < 0) & (t_top > 0) & (r_top <= R_TOP)
        _, t_in = cone_roots(o, d, rim, R_BOT - WALL, R_TOP - WALL, z_bot)  # Far inner wall.
        z_in = o[2] + t_in * d[:, 2]
        t_floor = (z_bot + FLOOR - o[2]) / d[:, 2]
        inside = np.where(z_in >= z_bot + FLOOR, t_in, t_floor)
        depth = np.full(len(d), np.nan)
        depth[top] = np.where(r_top >= R_TOP - WALL, t_top, inside)[top]
        depth[side] = t1[side]  # Front outer wall wins where the ray enters through the side.
        height = o[2] + depth * d[:, 2] - z_bot
    return depth, height


def counts(meas, exp, sel, tol):
    valid = sel & np.isfinite(exp) & (meas > 0.05)
    diff = meas - exp
    match = int(np.sum(valid & (np.abs(diff) <= tol)))
    nearer = int(np.sum(valid & (diff < -tol)))
    farther = int(np.sum(valid & (diff > tol)))
    return match, nearer, farther


def fit(meas, o, d, rim, tol, span, ring_only):
    """Grid search xy offset (10, 5, then 1 mm); returns (dx, dy, match, nearer, farther)."""
    def score(dx, dy):
        exp, h = expected_depth(o, d, rim + np.array([dx, dy, 0]))
        sel = h >= HEIGHT - RING if ring_only else np.ones(len(d), bool)
        m, n, f = counts(meas, exp, sel, tol)
        return m - f, (dx, dy, m, n, f)
    best = (-1e9, (0.0, 0.0, 0, 0, 0))
    for step, half in ((0.010, span), (0.005, 0.010), (0.001, 0.004)):
        cx, cy = best[1][:2]
        grid = np.arange(-half, half + 1e-9, step)
        best = max([best] + [score(cx + dx, cy + dy) for dx in grid for dy in grid],
                   key=lambda s: s[0])
    return best[1]


def support(m, f):
    return round(m / (m + f), 3) if m + f > 0 else ""


def main():
    p = argparse.ArgumentParser()
    p.add_argument("bag")
    p.add_argument("--out", default="/root/wrist_cup_presence_v2")
    p.add_argument("--frame", default="base_link")
    p.add_argument("--tcp", default="gripper_l_tcp")
    p.add_argument("--step", type=int, default=2, help="pixel subsampling")
    p.add_argument("--tol", type=float, default=0.010, help="m; depth match tolerance")
    p.add_argument("--span", type=float, default=0.06, help="m; offset search half range")
    p.add_argument("--idle_every", type=int, default=30, help="search every Nth stationary far frame")
    args = p.parse_args()
    os.makedirs(os.path.join(args.out, "snaps"), exist_ok=True)

    tf = Buffer(cache_time=Duration(seconds=3600))
    info, init, grip = None, [], []
    for topic, msg in reader(args.bag, ["/tf", "/tf_static", INFO, WRIST, "/joint_states"]):
        if topic == "/tf_static":
            for t in msg.transforms:
                tf.set_transform_static(t, "bag")
        elif topic == "/tf":
            for t in msg.transforms:
                tf.set_transform(t, "bag")
        elif topic == INFO:
            info = info or msg
        elif topic == "/joint_states":
            for name, pos in zip(msg.name, msg.position):
                if name.startswith("gripper_l"):
                    grip.append((stamp_s(msg.header), pos))
                    break
        elif msg.source == "wrist_left_init" and msg.valid:
            b = msg.body_position
            init.append((stamp_s(msg.header), np.array([b.x, b.y, b.z + HEIGHT / 2])))
    if info is None or not init:
        raise SystemExit(f"Missing depth camera_info or wrist_left_init ({len(init)})")
    it = np.array([i[0] for i in init])
    gt = np.array([g[0] for g in grip]) if grip else np.array([])
    K = np.array(info.k).reshape(3, 3)
    print(f"wrist_left_init valid {len(init)}, saved rim {np.round(init[-1][1], 4)}, "
          f"gripper samples {len(grip)}")

    rows, color, t0, idle = [], None, None, 0
    for topic, msg in reader(args.bag, [DEPTH, COLOR]):
        if topic == COLOR:
            color = msg
            continue
        t = stamp_s(msg.header)
        t0 = t if t0 is None else t0
        k = int(np.searchsorted(it, t, side="right")) - 1
        if k < 0:
            continue
        rim = init[k][1]
        try:
            R, o = lookup(tf, args.frame, msg.header.frame_id, t)
            _, tcp = lookup(tf, args.frame, args.tcp, t)
            _, tcp_prev = lookup(tf, args.frame, args.tcp, t - 0.1)
        except Exception:  # TF gap at this stamp.
            continue
        speed = float(np.linalg.norm(tcp - tcp_prev)) * 10
        near = float(np.linalg.norm(tcp[:2] - rim[:2])) < 0.1 and tcp[2] - rim[2] < 0.2
        if not near and speed < 0.02:
            idle += 1
            if idle % args.idle_every:
                continue
        raw = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        v, u = np.mgrid[0:msg.height:args.step, 0:msg.width:args.step]
        meas_all = raw[::args.step, ::args.step].astype(np.float32).ravel() * 0.001
        d_all = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1],
                          np.ones(u.shape)], -1).reshape(-1, 3) @ R.T
        # Pixels a cup within the search range could cover: enlarged model at the saved spot.
        exp0, _ = expected_depth(o, d_all, rim)
        reach = np.zeros(len(d_all), bool)
        for dx in (-args.span, 0, args.span):
            for dy in (-args.span, 0, args.span):
                reach |= np.isfinite(expected_depth(o, d_all, rim + np.array([dx, dy, 0]))[0])
        if reach.sum() < 30:
            rows.append({"t": round(t - t0, 3), "in_view": 0})
            continue
        meas, d = meas_all[reach], d_all[reach]
        e0, h0 = expected_depth(o, d, rim)
        m0, n0, f0 = counts(meas, e0, np.ones(len(d), bool), args.tol)
        start = time.perf_counter()
        bx, by, bm, bn, bf = fit(meas, o, d, rim, args.tol, args.span, False)
        rx, ry, rm, rn, rf = fit(meas, o, d, rim, args.tol, args.span, True)
        ms = (time.perf_counter() - start) * 1000
        g = grip[int(np.argmin(np.abs(gt - t)))][1] if len(gt) else float("nan")
        row = {
            "t": round(t - t0, 3), "in_view": 1, "gripper": round(g, 3), "init_k": k,
            "tcp_xy_mm": round(float(np.linalg.norm(tcp[:2] - rim[:2])) * 1000),
            "tcp_above_rim_mm": round(float(tcp[2] - rim[2]) * 1000),
            "tcp_speed_mm_s": round(speed * 1000), "cam_dist_mm": round(float(np.linalg.norm(o - rim)) * 1000),
            "m0": m0, "n0": n0, "f0": f0, "sup0": support(m0, f0),
            "best_dx_mm": round(bx * 1000), "best_dy_mm": round(by * 1000),
            "best_m": bm, "best_n": bn, "best_f": bf, "best_sup": support(bm, bf),
            "ring_dx_mm": round(rx * 1000), "ring_dy_mm": round(ry * 1000),
            "ring_m": rm, "ring_f": rf, "ring_sup": support(rm, rf), "fit_ms": round(ms),
        }
        rows.append(row)
        if near:  # Snapshot at the best offset for every near frame.
            eb, _ = expected_depth(o, d_all, rim + np.array([bx, by, 0]))
            full = raw.astype(np.float32) * 0.001
            img = cv2.applyColorMap((255 * (1 - np.clip((full - 0.05) / 0.5, 0, 1))).astype(np.uint8),
                                    cv2.COLORMAP_JET)
            img[raw == 0] = 0
            cls = np.zeros((len(d_all), 3), np.uint8)
            ok = np.isfinite(eb) & (meas_all > 0.05)
            diff = meas_all - eb
            cls[ok & (np.abs(diff) <= args.tol)] = (0, 255, 0)
            cls[ok & (diff > args.tol)] = (0, 0, 255)
            cls[ok & (diff < -args.tol)] = (255, 0, 0)
            cls = cv2.resize(cls.reshape(u.shape + (3,)), (msg.width, msg.height),
                             interpolation=cv2.INTER_NEAREST)
            img = np.where(cls.any(-1, keepdims=True), (0.4 * img + 0.6 * cls).astype(np.uint8), img)
            cv2.putText(img, f"t={row['t']:.1f} best({row['best_dx_mm']},{row['best_dy_mm']})mm "
                        f"sup {row['best_sup']} g{row['gripper']}", (6, 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
            if color is not None:
                c = np.frombuffer(color.data, np.uint8).reshape(color.height, color.step)
                c = c[:, :color.width * 3].reshape(color.height, color.width, 3)
                if color.encoding == "rgb8":
                    c = cv2.cvtColor(c, cv2.COLOR_RGB2BGR)
                img = np.hstack([img, cv2.resize(c, (msg.width, msg.height))])
            cv2.imwrite(os.path.join(args.out, "snaps", f"t{row['t']:06.2f}.jpg"), img)

    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(os.path.join(args.out, "frames.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    fitted = [r for r in rows if r.get("in_view") and r["best_m"] >= 30]
    print(f"frames {len(rows)}, fitted {len(fitted)}, fit time mean "
          f"{np.mean([r['fit_ms'] for r in fitted]):.0f} ms (offline grid, not optimized)")
    for name, sel in (("far stationary (initial pose)",
                       lambda r: r["tcp_xy_mm"] >= 100 and r["tcp_speed_mm_s"] < 20),
                      ("near (approach)", lambda r: r["tcp_xy_mm"] < 100)):
        group = [r for r in fitted if sel(r)]
        if not group:
            continue
        a = np.array([[r["best_dx_mm"], r["best_dy_mm"], r["ring_dx_mm"], r["ring_dy_mm"]]
                      for r in group], float)
        print(f"{name}: n {len(group)}, best offset median ({np.median(a[:, 0]):.0f}, "
              f"{np.median(a[:, 1]):.0f}) mm, IQR x {np.subtract(*np.percentile(a[:, 0], [75, 25])):.0f}"
              f" y {np.subtract(*np.percentile(a[:, 1], [75, 25])):.0f} | ring median "
              f"({np.median(a[:, 2]):.0f}, {np.median(a[:, 3]):.0f}) mm")
    print("near frames: t gripper tcp_xy/z speed | sup0 | best dx,dy sup (m/n/f) | ring dx,dy sup")
    for r in fitted:
        if r["tcp_xy_mm"] < 100:
            print(f"  {r['t']:6.2f} g{r['gripper']:+.2f} {r['tcp_xy_mm']:3d}/{r['tcp_above_rim_mm']:3d} "
                  f"v{r['tcp_speed_mm_s']:4d} | {r['sup0']} | ({r['best_dx_mm']:3d},{r['best_dy_mm']:3d}) "
                  f"{r['best_sup']} ({r['best_m']}/{r['best_n']}/{r['best_f']}) | "
                  f"({r['ring_dx_mm']:3d},{r['ring_dy_mm']:3d}) {r['ring_sup']}")
    # Rounds: runs of near frames; truth = first wrist_left_init after the visit (re-measured cup).
    near = [r for r in fitted if r["tcp_xy_mm"] < 100]
    visits, cur = [], []
    for r in near:
        if cur and r["t"] - cur[-1]["t"] > 1.0:
            visits.append(cur)
            cur = []
        cur.append(r)
    if cur:
        visits.append(cur)
    print("visits: holding = gripper > 0.6; offsets vs saved rim in base_link mm")
    for i, v in enumerate(visits, 1):
        saved = init[v[0]["init_k"]][1]
        end = v[-1]["t"] + t0
        after = [x for x in init if x[0] > end + 1.0]
        truth = "none (no valid re-measure)"
        if after:
            dt = (after[0][1] - saved) * 1000
            truth = f"({dt[0]:.0f}, {dt[1]:.0f}) mm at t={after[0][0] - t0:.1f}s"
        hold = [r for r in v if r["gripper"] > 0.6]
        print(f"visit {i}: {v[0]['t']:.1f}-{v[-1]['t']:.1f} s, frames {len(v)}, holding {len(hold)}; "
              f"truth (next init - saved) {truth}")
        for label, g in (("holding", hold), ("holding last 10", hold[-10:])):
            if not g:
                continue
            a = np.array([[r["best_dx_mm"], r["best_dy_mm"], r["ring_dx_mm"], r["ring_dy_mm"],
                           r["best_m"], r["best_f"]] for r in g], float)
            print(f"  {label}: best median ({np.median(a[:, 0]):.0f}, {np.median(a[:, 1]):.0f}) "
                  f"IQR ({np.subtract(*np.percentile(a[:, 0], [75, 25])):.0f}, "
                  f"{np.subtract(*np.percentile(a[:, 1], [75, 25])):.0f}) | ring median "
                  f"({np.median(a[:, 2]):.0f}, {np.median(a[:, 3]):.0f}) | match median "
                  f"{np.median(a[:, 4]):.0f} farther median {np.median(a[:, 5]):.0f}")
    print("wrote", args.out)


if __name__ == "__main__":
    main()
