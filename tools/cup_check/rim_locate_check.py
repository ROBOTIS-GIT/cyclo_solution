#!/usr/bin/env python3
"""Offline check of a fast rim locator for the approach-pose cup check (read-only bag analysis).

locate_rim(): rim-height band points -> vote for the center whose 35.5-44.5 mm annulus holds the
most points (2 mm grid, then 0.5 mm) -> one ring ray-cast at that center as negative evidence
(table seen where the rim should be). Compare with the slow ring grid fit (wrist_cup_presence.py).
Usage (inside the demo container, wrist_cup_presence.py in the same folder):
  python3 rim_locate_check.py /root/cup_moved_test --out /root/rim_locate_moved
"""
import argparse
import csv
import os
import time

import numpy as np
from wrist_cup_presence import (DEPTH, HEIGHT, INFO, RING, WRIST, Buffer, Duration,
                                counts, expected_depth, lookup, reader, stamp_s)

BAND = (-0.020, 0.010)         # m; band around the saved rim height
ANNULUS = (0.0355, 0.0445)     # m; rim top, outer/inner wall tops, +-1.5 mm noise
SPAN = 0.035                   # m; search half range around the saved center


def locate_rim(points, rim, span=SPAN):
    """points: Nx3 base_link. Returns (dx, dy, votes, band_points) of the best annulus center."""
    rel = points - rim
    keep = (rel[:, 2] > BAND[0]) & (rel[:, 2] < BAND[1])
    keep &= np.hypot(rel[:, 0], rel[:, 1]) < span + ANNULUS[1] + 0.005
    xy = rel[keep, :2]
    if len(xy) < 10:
        return 0.0, 0.0, 0, len(xy)
    best = (0.0, 0.0, -1)
    for step, half, cx, cy in ((0.002, span, 0.0, 0.0), (0.0005, 0.002, None, None)):
        if cx is None:
            cx, cy = best[0], best[1]
        grid = np.arange(-half, half + 1e-9, step)
        gx, gy = np.meshgrid(cx + grid, cy + grid)
        centers = np.stack([gx.ravel(), gy.ravel()], 1)
        r = np.hypot(xy[None, :, 0] - centers[:, None, 0], xy[None, :, 1] - centers[:, None, 1])
        votes = ((r >= ANNULUS[0]) & (r <= ANNULUS[1])).sum(1)
        i = int(np.argmax(votes))
        if votes[i] > best[2]:
            best = (centers[i, 0], centers[i, 1], int(votes[i]))
    return best[0], best[1], best[2], len(xy)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("bag")
    p.add_argument("--out", default="/root/rim_locate")
    p.add_argument("--frame", default="base_link")
    p.add_argument("--tcp", default="gripper_l_tcp")
    p.add_argument("--step", type=int, default=2)
    p.add_argument("--tol", type=float, default=0.010)
    p.add_argument("--idle_every", type=int, default=30)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)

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
    it = np.array([i[0] for i in init])
    gt = np.array([g[0] for g in grip])
    K = np.array(info.k).reshape(3, 3)

    rows, t0, idle = [], None, 0
    for topic, msg in reader(args.bag, [DEPTH]):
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
        if not near:
            idle += 1
            if speed >= 0.02 or idle % args.idle_every:
                continue
        start = time.perf_counter()
        raw = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        v, u = np.mgrid[0:msg.height:args.step, 0:msg.width:args.step]
        z = raw[::args.step, ::args.step].astype(np.float32).ravel() * 0.001
        d = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1],
                      np.ones(u.shape)], -1).reshape(-1, 3) @ R.T
        ok = z > 0.05
        points = o + d[ok] * z[ok, None]  # Depth along the optical axis: p = o + z * d.
        dx, dy, votes, band = locate_rim(points, rim)
        e, h = expected_depth(o, d, rim + np.array([dx, dy, 0]))
        m, n, f = counts(z, e, h >= HEIGHT - RING, args.tol)
        ms = (time.perf_counter() - start) * 1000
        g = grip[int(np.argmin(np.abs(gt - t)))][1] if len(gt) else float("nan")
        rows.append({"t": round(t - t0, 3), "near": int(near), "gripper": round(g, 3), "init_k": k,
                     "tcp_speed_mm_s": round(speed * 1000), "dx_mm": round(dx * 1000, 1),
                     "dy_mm": round(dy * 1000, 1), "votes": votes, "band": band,
                     "ring_m": m, "ring_n": n, "ring_f": f, "ms": round(ms, 1)})

    with open(os.path.join(args.out, "rim_locate.csv"), "w", newline="") as fcsv:
        w = csv.DictWriter(fcsv, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    far = [r for r in rows if not r["near"]]
    if far:
        a = np.array([[r["dx_mm"], r["dy_mm"], r["votes"]] for r in far])
        print(f"initial pose: n {len(a)}, offset median ({np.median(a[:, 0]):.1f}, "
              f"{np.median(a[:, 1]):.1f}) mm, IQR ({np.subtract(*np.percentile(a[:, 0], [75, 25])):.1f}, "
              f"{np.subtract(*np.percentile(a[:, 1], [75, 25])):.1f}), votes median {np.median(a[:, 2]):.0f}")
    print(f"time per frame: mean {np.mean([r['ms'] for r in rows]):.1f} ms, "
          f"max {np.max([r['ms'] for r in rows]):.1f} ms")
    near = [r for r in rows if r["near"]]
    visits, cur = [], []
    for r in near:
        if cur and r["t"] - cur[-1]["t"] > 1.0:
            visits.append(cur)
            cur = []
        cur.append(r)
    if cur:
        visits.append(cur)
    for i, vis in enumerate(visits, 1):
        saved = init[vis[0]["init_k"]][1]
        after = [x for x in init if x[0] > vis[-1]["t"] + t0 + 1.0]
        truth = "none"
        if after:
            dt = (after[0][1] - saved) * 1000
            truth = f"({dt[0]:.0f}, {dt[1]:.0f}) mm"
        hold = [r for r in vis if r["gripper"] > 0.6 and r["tcp_speed_mm_s"] < 20]
        print(f"visit {i}: {vis[0]['t']:.1f}-{vis[-1]['t']:.1f} s, stationary holding frames "
              f"{len(hold)}, truth {truth}")
        if hold:
            last = hold[-10:]
            a = np.array([[r["dx_mm"], r["dy_mm"], r["votes"], r["ring_m"], r["ring_f"]] for r in last])
            print(f"  last {len(last)}: offset median ({np.median(a[:, 0]):.1f}, {np.median(a[:, 1]):.1f}) "
                  f"IQR ({np.subtract(*np.percentile(a[:, 0], [75, 25])):.1f}, "
                  f"{np.subtract(*np.percentile(a[:, 1], [75, 25])):.1f}) votes median "
                  f"{np.median(a[:, 2]):.0f} ring m/f median {np.median(a[:, 3]):.0f}/{np.median(a[:, 4]):.0f}")
            for r in last:
                print(f"    {r['t']:.2f} ({r['dx_mm']:6.1f},{r['dy_mm']:6.1f}) votes {r['votes']:4d} "
                      f"band {r['band']:4d} ring m/n/f {r['ring_m']}/{r['ring_n']}/{r['ring_f']} {r['ms']} ms")
    print("wrote", args.out)


if __name__ == "__main__":
    main()
