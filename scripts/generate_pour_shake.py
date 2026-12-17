#!/usr/bin/env python3
"""Derive a slower menu 8 replay with a deeper tilt and continuous strokes. Offline, no ROS commands."""

import argparse
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from generate_sg2_targets import Arm
from pour_mcap import FIELDS, NS, read_base, read_profile, write_motion
from scipy.interpolate import BPoly, make_interp_spline
from scipy.spatial.transform import Rotation


def pull_toward_base(arm, rows, columns, times, names, ends, profile):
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
        poses[:, :3, 3] += weight[:, None] * profile.pull_m
        if not initial:
            # Bias the early discharge toward -Y, tapering before the far rim.
            u = np.clip((times[idx] - stages['pour_lower']) /
                        (stop - stages['pour_lower']), 0., 1.)
            early = weight * (1 - u**3 * (10 - 15*u + 6*u**2))
            poses[:, 1, 3] += early * profile.early_y_m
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


def tip_and_shake(arm, start, profile):
    duration_ns = profile.tip_ms * 1_000_000
    # The saved cup points toward +Y. Tip around base -X and move inward
    # to leave room for the longer stroke opposite the cup axis.
    pose = arm.fk(start)
    tilt = Rotation.from_euler("x", 125. - profile.tip_angle_deg, degrees=True)
    rotation = tilt.as_matrix() @ pose[:3, :3]
    tipped = np.array(arm.solve(pose[:3, 3] + profile.tip_offset_m, rotation, start))
    zero = np.zeros_like(start)
    ramp = BPoly.from_derivatives([0., duration_ns / NS], [[start, zero, zero], [tipped, zero, zero]])
    step = 10_000_000
    t = np.arange(0, duration_ns + step, step)
    offsets, shake = strokes(arm, tipped, profile)
    times = np.r_[t[1:], duration_ns + offsets, duration_ns + offsets[-1] + t[1:]]
    rows = []
    for order, middle in enumerate(shake):
        forward = ramp(t / NS, nu=order)
        reverse = forward[-2::-1] * (-1)**order
        rows.append(np.vstack((forward[1:], middle, reverse)))
    return times, rows


def strokes(arm, start, profile):
    stroke = np.asarray(profile.stroke_m)
    half_ns = profile.half_ms * 1_000_000
    entry_ns = profile.entry_ms * 1_000_000
    pose = arm.fk(start)
    # Fit joint displacements at four heights. A straight joint line bows
    # sideways at larger amplitudes. Keep the same IK seed for each height.
    levels = np.linspace(0, 1, 4)
    targets = [start] + [
        arm.solve(pose[:3, 3] + stroke * z, pose[:3, :3], start)
        for z in levels[1:]
    ]
    coeff = np.polynomial.polynomial.polyfit(levels, np.array(targets) - start, 3)
    coeff[0] = 0

    # The middle half-cycles follow 3u²-2u³. Carry acceleration through
    # each reversal. Longer quintic entry and exit connect to rest.
    turn = 6 / (half_ns / NS)**2
    rest = [0., 0., 0.]
    turns = [[1., 0., -turn] if i % 2 == 0 else [0., 0., turn]
             for i in range(2*profile.cycles - 1)]
    knots = [0] + [entry_ns + i*half_ns for i in range(len(turns))]
    knots.append(knots[-1] + entry_ns)
    wave = BPoly.from_derivatives(np.array(knots) / NS, [rest, *turns, rest])
    times = np.arange(10_000_000, knots[-1] + 1, 10_000_000)
    z, dz, ddz = [wave(times / NS, nu=i)[:, None] for i in range(3)]
    if z.min() < -1e-9 or z.max() > 1 + 1e-9 or np.any(dz[times < entry_ns] < -1e-9):
        raise ValueError('Stroke timing produces overshoot or reversal')
    slope = coeff[1] + z*(2*coeff[2] + 3*z*coeff[3])
    q = start + z*(coeff[1] + z*(coeff[2] + z*coeff[3]))
    v = slope * dz
    a = slope * ddz + (2*coeff[2] + 6*z*coeff[3]) * dz**2
    if np.any(q < arm.lower) or np.any(q > arm.upper):
        raise ValueError('Stroke exceeds the arm joint position bounds')
    poses = np.array([arm.fk(row) for row in q])
    offsets = poses[:, :3, 3] - pose[:3, 3]
    error = np.linalg.norm(offsets - z * stroke, axis=1).max()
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


def derive(data, arm, profile):
    if data['end_angle_deg'] != 125.:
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
    pull_toward_base(arm, rows, columns, times, names, ends, profile)
    if not np.array_equal(rows[0][i], rows[0][i+1]):
        raise ValueError('Pull changed the stationary hold')
    offsets, shake = tip_and_shake(arm, rows[0][i, columns], profile)
    pause_end = round(begin / profile.speed) + profile.pause_ms * 1_000_000
    shake_end = pause_end + int(offsets[-1])

    def retime(ns):
        if ns <= begin:
            return round(ns / profile.speed)
        if ns == end:
            return pause_end
        return shake_end + round((ns - end) / profile.speed)

    times = np.insert(np.array([retime(int(t)) for t in times]), i+2, pause_end + offsets)
    for order, (row, values) in enumerate(zip(rows, shake)):
        extra = np.tile(row[i], (len(offsets), 1))
        extra[:, columns] = values
        rows[order] = np.insert(row * profile.speed**order, i+2, extra, axis=0)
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
        f'source={data["generated"]}', f'tip_angle_deg={profile.tip_angle_deg}',
        f'shake_cycles={profile.cycles}', f'speed={profile.speed}']
    data['generated'] = datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
    print(f'{len(times)} points, {times[-1]/NS:.3f} s')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True, help='Motion YAML or default selector')
    parser.add_argument('--urdf', type=Path, required=True)
    args = parser.parse_args()
    directory, profile = read_profile(args.config)
    arm = Arm(ET.parse(args.urdf), 'right', tcp_joint='gripper_r_tcp_joint')
    source = (directory / profile.source).read_bytes()
    data = read_base(directory / profile.source)
    derive(data, arm, profile)
    write_motion(directory, profile, source, data)
    print(directory / profile.trajectory)


if __name__ == '__main__':
    main()
