#!/usr/bin/env python3
"""Direction error and time of both hybrid_orientation_method values, on the same detections.

Without --frames: synthetic whole-box scenes (test/box_scene.py), no YOLO needed. With --frames:
NPZ files c (n, h, w, 3 BGR), d (n, h, w uint16 mm), k, dd, named '...__<layout>[_...].npz',
against --labels JSON {layout: [4 top face corners in px, ...]}, with the YOLO weights of the
task file.
Standing error is mod 90; for lying cells 'flip' is the share with long and short side swapped,
over labels that show the known sides (a leaning cell looks wider: which side is long is unclear).
"""
import argparse
from dataclasses import fields, replace
import glob
import json
import math
from multiprocessing import Pool
import os
import sys

import cv2
import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'test')]
from ffw_vision.hybrid_detector import detect_hybrid, HybridParams  # noqa: E402
from ffw_vision.obb_detector import on_plane_px, yolo_obb_detector  # noqa: E402
from ffw_vision.seg_detector import (  # noqa: E402
    pixel_rays, plane_axes, project, yolo_segmenter)

METHODS = ('legacy', 'rectangle_fit')
CONDITIONS = ('normal', 'box 45 off', 'stripes', 'box 45 + stripes', 'neighbor', 'hidden',
              'bad depth', 'tilted', 'no mask')
MATCH_PX = 6  # labelled cell = detection center this close


def task_params(path):
    with open(path) as f:
        raw = yaml.safe_load(f)['/**']['ros__parameters']
    names = {f.name for f in fields(HybridParams)}
    return HybridParams(**{k: v for k, v in raw.items() if k in names}), raw


def long_deg(obj, k, d, n, plane_d):
    """Direction of the reported long side on the plane, deg."""
    a, b = plane_axes(n)
    tip = (obj.u + 10 * math.cos(obj.angle), obj.v + 10 * math.sin(obj.angle))
    p = on_plane_px([(obj.u, obj.v), tip], k, d, n, plane_d, obj.plane_height)
    return math.degrees(math.atan2((p[1] - p[0]) @ b, (p[1] - p[0]) @ a))


def label_deg(corners, k, d, n, plane_d, level):
    """(long side direction of a labelled face on the plane, does it show the known sides)."""
    a, b = plane_axes(n)
    c = on_plane_px(corners, k, d, n, plane_d, level)
    sides = [(c[1] - c[0] + c[2] - c[3]) / 2, (c[2] - c[1] + c[3] - c[0]) / 2]
    sizes = [float(np.linalg.norm(s)) for s in sides]
    rad = [math.atan2(s @ b, s @ a) for s in sides]
    mean = math.degrees(np.angle(sum(w * np.exp(4j * r) for w, r in zip(sizes, rad)))) / 4
    long_side = math.degrees(rad[int(sizes[1] > sizes[0])])
    clear = min(sizes) <= 0.040 and max(sizes) >= 1.2 * min(sizes)
    return mean + 90 * round((long_side - mean) / 90), clear


def turned(corners, deg, k, d, n, plane_d):
    p = on_plane_px(corners, k, d, n, plane_d, 0.04)
    rel, t = p - p.mean(axis=0), math.radians(deg)
    return project(p.mean(axis=0) + math.cos(t) * rel + math.sin(t) * np.cross(n, rel), k, d)


def synthetic(job):
    """[(condition, method, pose, error mod 180, clear, fit ms per cell)]"""
    from box_scene import BoxScene
    from test_seg_detector import grow, K
    condition, up, seed, params = job
    rng = np.random.default_rng(seed)
    x, y, deg = *rng.uniform(-0.03, 0.03, 2), rng.uniform(0, 180)
    boxes, options = [(x, y, deg, up)], {'noise': 0.001}
    turn = rng.normal(45 if '45' in condition else 0, 4)
    if 'stripes' in condition:
        options['stripes_deg'] = rng.uniform(25, 65)
    elif condition in ('neighbor', 'hidden'):
        way, gap = rng.uniform(0, 2 * math.pi), 0.043 if condition == 'neighbor' else 0.036
        boxes.append((x + gap * math.cos(way), y + gap * math.sin(way), rng.uniform(0, 180),
                      'mid' if condition == 'neighbor' else 'long'))
    elif condition == 'bad depth':
        options.update(noise=0.003, holes=0.35)
    elif condition == 'tilted':
        boxes[0] += (rng.choice((-1, 1)) * rng.uniform(8, 18),)
    s = BoxScene(boxes, seed=seed, **options)
    segments = [] if condition == 'no mask' else [(grow(m, 1), 0.9) for m in s.masks if m.any()]
    rows = []
    for method in METHODS:
        timings = {}
        objects, plane = detect_hybrid(
            s.color, s.depth, K, s.d, segments, [(s.corners(0, turn, 1.1), 0.9)],
            replace(params, hybrid_orientation_method=method), timings=timings)
        for obj in objects:
            a, b = plane_axes(plane[0])
            truth = math.degrees(math.atan2(s.boxes[0][1] @ b, s.boxes[0][1] @ a))
            rows.append((condition, method, 'standing' if up == 'long' else 'lying',
                         long_deg(obj, K, s.d, *plane) - truth, True,
                         timings.get('rect_fit', 0.0) * 1000))
    return rows


def recorded(job):
    color, depth, k, d, segments, boxes, labels, params, turn = job
    cv2.setNumThreads(1)
    depth = np.where(depth == 0, np.nan, depth * 0.001).astype(np.float32)
    rays = pixel_rays(color.shape[1], color.shape[0], k, d)
    if turn:
        _, plane = detect_hybrid(color, depth, k, d, [], [], params, rays)
        if plane is None:
            return []
        boxes = [(turned(c, turn, k, d, *plane), score) for c, score in boxes]
    centers, rows = np.array([np.mean(c, axis=0) for c in labels]), []
    for method in METHODS:
        timings = {}
        objects, plane = detect_hybrid(
            color, depth, k, d, segments, boxes,
            replace(params, hybrid_orientation_method=method), rays, timings=timings)
        for obj in objects:
            dist = np.hypot(*(centers - (obj.u, obj.v)).T)
            if obj.ambiguous or dist.min() >= MATCH_PX:
                continue
            truth, clear = label_deg(labels[int(dist.argmin())], k, d, *plane, obj.plane_height)
            rows.append(('recorded', method, obj.pose_label,
                         long_deg(obj, k, d, *plane) - truth, clear,
                         timings.get('rect_fit', 0.0) * 1000 / len(objects)))
    return rows


def recorded_jobs(args, params, raw):
    models = os.path.join(ROOT, 'models')
    segment = yolo_segmenter(os.path.join(models, raw['model_file']), raw['imgsz'])
    find = yolo_obb_detector(os.path.join(models, raw['obb_model_file']), raw['obb_imgsz'])
    labels = {}
    for path in args.labels:
        with open(path) as f:
            labels.update({int(name): cells for name, cells in json.load(f).items()})
    for path in sorted(glob.glob(os.path.join(args.frames, '*.npz'))):
        layout = int(os.path.basename(path)[:-4].split('__')[-1].split('_')[0])
        with np.load(path) as z:
            colors, depths, k, d = z['c'], z['d'], z['k'], z['dd']
        for color, depth in list(zip(colors, depths))[::args.step]:
            yield (color, depth, k, d, segment(color, params.conf), find(color, params.conf),
                   labels[layout], params, args.turn_boxes)


def report(rows):
    print(f'{"condition":17s} {"pose":8s} {"method":13s}    n   mean    p95   >10    >30'
          '    flip  fit ms/cell')
    for key in dict.fromkeys((r[0], r[2], r[1]) for r in sorted(rows, key=lambda r: r[2])):
        group = [r for r in rows if (r[0], r[2], r[1]) == key]
        turn = np.array([r[3] for r in group])
        error = np.abs((turn + 45) % 90 - 45)
        clear = np.array([r[4] for r in group])
        flip = '     -'
        if key[1] == 'lying' and clear.any():
            flip = f'{100 * (np.abs((turn[clear] + 90) % 180 - 90) > 45).mean():5.1f}%'
        print(f'{key[0]:17s} {key[1]:8s} {key[2]:13s} {len(group):4d} {error.mean():6.2f} '
              f'{np.percentile(error, 95):6.1f} {100 * (error > 10).mean():5.1f}% '
              f'{100 * (error > 30).mean():5.1f}%  {flip}'
              f'  {np.median([r[5] for r in group]):5.1f}')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--task',
                        default=os.path.join(ROOT, 'config/dynamixel_basket_hybrid.yaml'))
    parser.add_argument('--frames', help='folder of recorded NPZ files')
    parser.add_argument('--labels', nargs='+', default=[])
    parser.add_argument('--step', type=int, default=3, help='use every n-th recorded frame')
    parser.add_argument('--turn-boxes', type=float, default=0.0, help='turn the OBB boxes, deg')
    parser.add_argument('--scenes', type=int, default=40, help='synthetic scenes per row')
    parser.add_argument('--weights', type=float, nargs=3, metavar=('EDGE', 'DEPTH', 'MASK'))
    parser.add_argument('--jobs', type=int, default=8, help='1 for undisturbed times')
    args = parser.parse_args()
    params, raw = task_params(args.task)
    if args.weights:
        params = replace(params, **dict(zip(
            ('rect_edge_weight', 'rect_depth_weight', 'rect_mask_weight'), args.weights)))
    if args.frames:
        work, jobs = recorded, recorded_jobs(args, params, raw)
    else:
        work = synthetic
        jobs = [(c, 'long' if standing else ('mid', 'short')[i % 2], i, params)
                for standing in (True, False) for c in CONDITIONS for i in range(args.scenes)]
    if args.jobs > 1:
        with Pool(args.jobs) as pool:
            rows = [row for part in pool.imap(work, jobs) for row in part]
    else:
        rows = [row for job in jobs for row in work(job)]
    report(rows)


if __name__ == '__main__':
    main()
