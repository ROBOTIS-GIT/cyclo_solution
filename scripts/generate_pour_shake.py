#!/usr/bin/env python3
"""Derive a slower menu 8 replay with a deeper tilt and continuous strokes. Offline, no ROS commands."""

import argparse
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml
from generate_sg2_targets import Arm, RosDumper
from scipy.interpolate import BPoly, make_interp_spline
from scipy.spatial.transform import Rotation

SPEED = 0.9
STROKE = np.array([0., -.024, .024])
PULL = np.array([-.020, .002, .010])  # Keep the diagonal peak inside the rim margin.
PAUSE_NS = 200_000_000
ENTRY_NS = 630_000_000
HALF_NS = 490_000_000
CYCLES = 2
EARLY_Y = -.032
NS = 1_000_000_000
FIELDS = ('positions', 'velocities', 'accelerations')


@dataclass(frozen=True)
class Tip:
    extra_deg: float
    offset: np.ndarray
    duration_ns: int


TIPS = {
    140: Tip(15., np.array([0., .025, .010]), 1_100_000_000),
    180: Tip(55., np.array([-.030, .080, .075]), 1_800_000_000),
}


def pull_toward_base(arm, rows, columns, times, names, ends):
    # SG2 arm_base_link is translated but not rotated relative to base_link.
    # Fit only the IK correction so the original joint derivatives are retained.
    stages = dict(zip(names, ends, strict=True))
    hold = stages['pour_hold']
    release = hold + (stages['pour_rise'] - hold) // 2
    for start, stop, initial, final in (
        (stages['pour_tilt'], stages['pour_sweep'], 0., 1.),
        (hold, stages['pour_return_via'], 1., 0.),
    ):
        idx = np.flatnonzero((times >= start) & (times <= stop))
        t = (times[idx] - start) / NS
        ramp_start, ramp_end = ((start, stages['pour_lower']) if not initial else (release, stop))
        u = np.clip((times[idx] - ramp_start) / (ramp_end - ramp_start), 0., 1.)
        weight = initial + (final - initial) * u**3 * (10 - 15*u + 6*u**2)
        original = rows[0][np.ix_(idx, columns)]
        poses = np.array([arm.fk(q) for q in original])
        poses[:, :3, 3] += weight[:, None] * PULL
        if not initial:
            # Bias the early discharge toward -Y, tapering before the far rim.
            u = np.clip((times[idx] - stages['pour_lower']) /
                        (stop - stages['pour_lower']), 0., 1.)
            early = weight * (1 - u**3 * (10 - 15*u + 6*u**2))
            poses[:, 1, 3] += early * EARLY_Y
        # Sparse IK samples avoid amplifying solver noise in acceleration and jerk.
        knots = np.unique(np.r_[np.arange(0, len(idx)-4, 8), len(idx)-1])
        corrections = [
            arm.solve(poses[k, :3, 3], poses[k, :3, :3], original[k]) - original[k]
            if weight[k] else np.zeros(len(columns)) for k in knots
        ]
        bc = [(1, np.zeros(len(columns))), (2, np.zeros(len(columns)))]
        spline = make_interp_spline(t[knots], corrections, k=5, bc_type=(bc, bc))
        for order, row in enumerate(rows):
            delta = spline(t, nu=order)
            delta[[0, -1]] = 0 if order else [corrections[0], corrections[-1]]
            row[np.ix_(idx, columns)] += delta
        actual = np.array([arm.fk(q) for q in rows[0][np.ix_(idx, columns)]])
        error = np.linalg.norm(actual[:, :3, 3] - poses[:, :3, 3], axis=1).max()
        angle = Rotation.from_matrix(actual[:, :3, :3] @ poses[:, :3, :3].transpose(0, 2, 1))
        print(f'Pull TCP error {error*1000:.3f} mm, rotation {np.degrees(angle.magnitude().max()):.4f} deg')
        if error > .0001 or angle.magnitude().max() > .0005:
            raise ValueError('Pull deviates from the requested pull offset or orientation')


def tip_and_shake(arm, start, tip):
    # The saved cup points toward +Y. Tip around base -X and move inward
    # to leave room for the longer stroke opposite the cup axis.
    pose = arm.fk(start)
    rotation = Rotation.from_euler('x', -tip.extra_deg, degrees=True).as_matrix() @ pose[:3, :3]
    tipped = np.array(arm.solve(pose[:3, 3] + tip.offset, rotation, start))
    zero = np.zeros_like(start)
    ramp = BPoly.from_derivatives([0., tip.duration_ns / NS], [[start, zero, zero], [tipped, zero, zero]])
    step = 10_000_000
    t = np.arange(0, tip.duration_ns + step, step)
    offsets, shake = strokes(arm, tipped)
    times = np.r_[t[1:], tip.duration_ns + offsets, tip.duration_ns + offsets[-1] + t[1:]]
    rows = []
    for order, middle in enumerate(shake):
        forward = ramp(t / NS, nu=order)
        reverse = forward[-2::-1] * (-1)**order
        rows.append(np.vstack((forward[1:], middle, reverse)))
    return times, rows


def strokes(arm, start):
    pose = arm.fk(start)
    # Fit joint displacements at four heights. A straight joint line bows
    # sideways at larger amplitudes. Keep the same IK seed for each height.
    levels = np.linspace(0, 1, 4)
    targets = [start] + [
        arm.solve(pose[:3, 3] + STROKE * z, pose[:3, :3], start)
        for z in levels[1:]
    ]
    coeff = np.polynomial.polynomial.polyfit(levels, np.array(targets) - start, 3)
    coeff[0] = 0

    # The middle half-cycles follow 3u²-2u³. Carry acceleration through
    # each reversal. Longer quintic entry and exit connect to rest.
    turn = 6 / (HALF_NS / NS)**2
    rest = [0., 0., 0.]
    turns = [[1., 0., -turn] if i % 2 == 0 else [0., 0., turn]
             for i in range(2*CYCLES - 1)]
    knots = [0] + [ENTRY_NS + i*HALF_NS for i in range(len(turns))]
    knots.append(knots[-1] + ENTRY_NS)
    wave = BPoly.from_derivatives(np.array(knots) / NS, [rest, *turns, rest])
    times = np.arange(10_000_000, knots[-1] + 1, 10_000_000)
    z, dz, ddz = [wave(times / NS, nu=i)[:, None] for i in range(3)]
    slope = coeff[1] + z*(2*coeff[2] + 3*z*coeff[3])
    q = start + z*(coeff[1] + z*(coeff[2] + z*coeff[3]))
    v = slope * dz
    a = slope * ddz + (2*coeff[2] + 6*z*coeff[3]) * dz**2
    if np.any(q < arm.lower) or np.any(q > arm.upper):
        raise ValueError('Stroke exceeds the arm joint position bounds')
    poses = np.array([arm.fk(row) for row in q])
    offsets = poses[:, :3, 3] - pose[:3, 3]
    error = np.linalg.norm(offsets - z * STROKE, axis=1).max()
    angle = Rotation.from_matrix(poses[:, :3, :3] @ pose[:3, :3].T).magnitude().max()
    if (not np.isfinite(poses).all() or offsets[:, 2].min() < -1e-8 or
            error > .0001 or angle > .0005):
        raise ValueError('Stroke deviates from the diagonal TCP target')
    print(f'TCP lift {offsets[:, 2].max()*1000:.3f} mm, path error {error*1000:.3f} mm, '
          f'rotation {np.degrees(angle):.4f} deg')
    return times, (q, v, a)


def check_limits(data, times, rows, columns):
    settings = dict(zip(data['settings_names'], data['settings_values'], strict=True))
    # Same quintic interpolation as validate_smooth_path. Sample at <= 2 ms.
    t = times / NS
    spline = BPoly.from_derivatives(t, np.stack(rows, axis=1)[:, :, columns])
    samples = np.concatenate([np.linspace(x, y, max(5, int(np.ceil((y-x)/.002))) + 1)
                              for x, y in zip(t, t[1:])])
    for order, key in enumerate(('velocity', 'acceleration', 'jerk'), 1):
        peaks = np.abs(spline(samples, nu=order)).max(axis=0)
        for j, peak in zip(columns, peaks):
            name = data['joint_names'][j]
            limit = float(settings[f'robot_description_planning.joint_limits.{name}.max_{key}'])
            if not np.isfinite(peak) or not peak <= limit:
                raise ValueError(f'{name} {key} {peak} exceeds {limit}')
        print(f'Peak {key}: {peaks.max():.4f} rad/s^{order}')


def derive(data, arm, tip_angle=140):
    tip = TIPS[tip_angle]
    if data['end_angle_deg'] + tip.extra_deg != tip_angle:
        raise ValueError('Expected a 125 degree sweep endpoint')
    names = data['segment_names']
    hold = names.index('pour_hold')
    ends = [round(s * NS) for s in data['segment_end_times']]
    times = np.asarray(data['time_from_start_ns'], dtype=np.int64)
    begin, end = (round(data[k] * NS) for k in ('hold_start', 'hold_end'))
    i = times.tolist().index(begin)
    width = len(data['joint_names'])
    rows = [np.asarray(data[k], dtype=float).reshape(len(times), width) for k in FIELDS]
    if ('pour_shake' in names or names[hold-1] != 'pour_sweep' or
            ends[hold-1:hold+1] != [begin, end] or times[i+1] != end or
            not np.array_equal(rows[0][i], rows[0][i+1]) or
            any(np.any(row[i:i+2]) for row in rows[1:])):
        raise ValueError('Expected a stationary hold immediately after pour_sweep')
    columns = [data['joint_names'].index(name) for name in arm.names]
    if data['frame'] != 'base_link':
        raise ValueError('Expected SG2 replay in base_link')
    pull_toward_base(arm, rows, columns, times, names, ends)
    if not np.array_equal(rows[0][i], rows[0][i+1]):
        raise ValueError('Pull changed the stationary hold')
    offsets, shake = tip_and_shake(arm, rows[0][i, columns], tip)
    pause_end = round(begin / SPEED) + PAUSE_NS
    shake_end = pause_end + int(offsets[-1])

    def retime(ns):
        if ns <= begin:
            return round(ns / SPEED)
        if ns == end:
            return pause_end
        return shake_end + round((ns - end) / SPEED)

    times = np.insert(np.array([retime(int(t)) for t in times]), i+2, pause_end + offsets)
    for order, (row, values) in enumerate(zip(rows, shake)):
        extra = np.tile(row[i], (len(offsets), 1))
        extra[:, columns] = values
        rows[order] = np.insert(row * SPEED**order, i+2, extra, axis=0)
    if np.any(rows[0][:, columns] < arm.lower) or np.any(rows[0][:, columns] > arm.upper):
        raise ValueError('Replay exceeds the arm joint position bounds')
    check_limits(data, times, rows, columns)
    for key, row in zip(FIELDS, rows):
        data[key] = row.ravel().tolist()
    data['time_from_start_ns'] = times.tolist()
    data['point_count'] = len(times)
    names.insert(hold+1, 'pour_shake')
    data['segment_end_times'] = [retime(t) / NS for t in ends]
    data['segment_end_times'].insert(hold+1, shake_end / NS)
    data['hold_start'], data['hold_end'] = retime(begin) / NS, pause_end / NS
    data['generator'] = data.get('generator', []) + [
        f'source={data["generated"]}', f'speed={SPEED}', f'shake_height_m={STROKE[2]}',
        f'shake_y_m={STROKE[1]}', f'pour_x_m={PULL[0]}', f'pour_y_m={PULL[1]}',
        f'early_y_m={EARLY_Y}', f'pour_z_m={PULL[2]}', f'tip_extra_deg={tip.extra_deg}', f'tip_s={tip.duration_ns / NS}',
        f'tip_x_m={tip.offset[0]}', f'tip_y_m={tip.offset[1]}', f'tip_z_m={tip.offset[2]}',
        f'shake_half_s={HALF_NS / NS}', f'shake_entry_s={ENTRY_NS / NS}', f'shake_cycles={CYCLES}']
    data['generated'] = datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
    print(f'{len(times)} points, {times[-1]/NS:.3f} s')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=Path('config/pour_fixed_trajectory.yaml'))
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tip-angle', type=int, choices=TIPS, default=140,
                        help='Cup tilt in degrees during both strokes')
    args = parser.parse_args()
    root = ET.parse(args.urdf)
    arm = Arm(root, 'right', tcp_joint='gripper_r_tcp_joint')
    params = yaml.safe_load(args.input.read_text())['handover_demo']['ros__parameters']
    data = {key.removeprefix('pour_fixed.'): value for key, value in params.items()}
    derive(data, arm, args.tip_angle)
    output = {'handover_demo': {'ros__parameters': {f'pour_fixed.{k}': v for k, v in data.items()}}}
    with args.output.open('x') as stream:
        yaml.dump(output, stream, Dumper=RosDumper, default_flow_style=None, sort_keys=False,
                  width=160)


if __name__ == '__main__':
    main()
