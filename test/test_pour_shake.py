"""Offline regression checks for the menu 8 replay variant."""

import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import numpy as np

SOURCE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SOURCE / 'scripts'))
from generate_pour_shake import check_limits, derive
from generate_sg2_targets import Arm
from pour_mcap import FIELDS, NS, read_base, read_motion, read_profile, write_motion


def read(name):
    return read_motion(*read_profile(SOURCE / 'config' / name))


class TestPourShake(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.old = read_base(SOURCE / 'config/trajectories/pour_base.mcap')
        cls.new = read('pour_fixed_shake.yaml')

    def test_base_mcap(self):
        self.assertEqual(len(self.old['joint_names']), 16)
        self.assertTrue(self.old['settings_names'])
        self.assertNotIn('pour_shake', self.old['segment_names'])
        with self.assertRaisesRegex(ValueError, 'base MCAP'):
            read_base(SOURCE / 'config/trajectories/pour_140.mcap')

    def test_replay(self):
        self.assertEqual(self.new, read('pour_fixed_shake_140.yaml'))
        self.check_replay(self.new, 140)

    def test_inverted_replay(self):
        self.check_replay(read('pour_fixed_shake_180.yaml'), 180)

    def check_replay(self, data, target_angle):
        _, profile = read_profile(SOURCE / 'config' / f'pour_fixed_shake_{target_angle}.yaml')
        half_ns = profile.half_ms * 1_000_000
        entry_ns = profile.entry_ms * 1_000_000
        pull = np.array(profile.pull_m)
        stroke = np.array(profile.stroke_m)
        for key in ('start', 'basket', 'frame', 'joint_names', 'settings_names', 'settings_values'):
            self.assertEqual(self.old[key], data[key])
        names = data['segment_names']
        times = data['time_from_start_ns']
        self.assertEqual(len(times), data['point_count'])
        self.assertTrue(np.all(np.diff(times) > 0))
        indices = [times.index(round(t * NS)) for t in data['segment_end_times']]
        self.assertEqual(indices[-1], len(times)-1)
        hold = names.index('pour_hold')
        self.assertEqual(names[hold+1], 'pour_shake')
        self.assertEqual(data['segment_end_times'][hold-1:hold+1],
                         [data['hold_start'], data['hold_end']])
        begin, pause, end = indices[hold-1:hold+2]
        self.assertEqual(begin+1, pause)
        width = len(data['joint_names'])
        columns = [data['joint_names'].index(f'arm_r_joint{i}') for i in range(1, 8)]
        rows = []
        for order, key in enumerate(FIELDS):
            old = np.array(self.old[key]).reshape(-1, width)
            new = np.array(data[key]).reshape(-1, width)
            rows.append(new)
            baseline = old * profile.speed**order
            aligned = np.vstack((new[:pause+1], new[end+1:]))
            np.testing.assert_array_equal(np.delete(aligned, columns, axis=1),
                                          np.delete(baseline, columns, axis=1))
            before = indices[names.index('pour_tilt')] + 1
            after = indices[names.index('pour_return_via')] - (end - pause)
            np.testing.assert_array_equal(aligned[:before], baseline[:before])
            np.testing.assert_array_equal(aligned[after:], baseline[after:])
            np.testing.assert_array_equal(new[begin], new[pause])
            np.testing.assert_array_equal(new[pause], new[end])
            fixed = np.delete(new[pause:end+1], columns, axis=1)
            self.assertTrue(np.all(fixed == fixed[0]))
            if order:
                self.assertFalse(np.any(new[pause]))
        self.assertIn(f"shake_cycles={profile.cycles}", data["generator"])
        tip = times.index(times[pause] + profile.tip_ms * 1_000_000)
        turns = [times.index(times[tip] + entry_ns + i * half_ns)
                 for i in range(2 * profile.cycles - 1)]
        self.assertEqual(times[end] - times[turns[-1]], entry_ns + profile.tip_ms * 1_000_000)
        model = os.getenv('SG2_TEST_URDF', SOURCE / 'build/sg2_extended_grippers.urdf')
        arm = Arm(ET.parse(model), 'right', tcp_joint='gripper_r_tcp_joint')
        for i, turn in enumerate(turns):
            target = turns[0] if i % 2 == 0 else tip
            np.testing.assert_allclose(rows[0][turn], rows[0][target], atol=1e-12)
            np.testing.assert_allclose(rows[1][turn], 0, atol=1e-12)
            # Reverse without settling between strokes.
            # At zero velocity the TCP acceleration is J(q) times joint acceleration.
            q = rows[0][turn, columns]
            dq = rows[2][turn, columns] * 1e-5
            accel = (arm.fk(q + dq)[:3, 3] - arm.fk(q - dq)[:3, 3]) / 2e-5
            direction = -1 if i % 2 == 0 else 1
            np.testing.assert_allclose(accel, direction * stroke * 6 / (half_ns/NS)**2,
                                       atol=.001)
        original = np.array(self.old['positions']).reshape(-1, width)
        anchor = arm.fk(original[begin, columns])
        lower = indices[names.index('pour_lower')]
        mid = indices[names.index('pour_sweep_mid')]
        for i in (lower, mid, begin, pause, end):
            old_pose = arm.fk(original[i, columns]) if i < begin else anchor
            pose = arm.fk(rows[0][i, columns])
            delta = pose[:3, 3] - old_pose[:3, 3]
            if i == mid:
                self.assertAlmostEqual(delta[1], pull[1] + profile.early_y_m / 2, delta=.0002)
            else:
                expected = pull + ([0, profile.early_y_m, 0] if i == lower else 0)
                np.testing.assert_allclose(delta, expected, atol=1e-5)
            np.testing.assert_allclose(pose[:3, :3], old_pose[:3, :3], atol=1e-5)

        tipped = arm.fk(rows[0][tip, columns])
        # TCP +X follows the cup axis.
        angle = np.degrees(np.arccos(tipped[2, 0]))
        self.assertAlmostEqual(angle, target_angle, delta=.02)
        for i in (tip, *turns[::2]):
            pose = arm.fk(rows[0][i, columns])
            expected = pull + profile.tip_offset_m + (stroke if i != tip else 0)
            np.testing.assert_allclose(pose[:3, 3] - anchor[:3, 3], expected, atol=1e-5)
            np.testing.assert_allclose(pose[:3, :3], tipped[:3, :3], atol=1e-5)

        # Low lip of the 135 mm cup relative to the recorded basket.
        poses = np.array([arm.fk(q) for q in rows[0][lower:end+1, columns]])
        lip = poses @ [.135 - .124, .0425, .040, 1.]
        x, y, _, yaw = data['basket']
        c, s = np.cos(yaw), np.sin(yaw)
        local = (lip[:, :2] - [x, y]) @ [[c, -s], [s, c]]
        self.assertTrue(np.all(np.abs(local) <= np.array([.150, .110]) - .030))
        check_limits(data, np.array(times), rows, columns)

    def test_rejects_stale_motion(self):
        folder, profile = read_profile(SOURCE / 'config/pour_fixed_shake.yaml')
        with self.assertRaisesRegex(ValueError, 'Regenerate'):
            read_motion(folder, replace(profile, cycles=profile.cycles + 1))
        with self.assertRaisesRegex(ValueError, 'Regenerate'):
            read_motion(folder, replace(profile, trajectory='trajectories/pour_180.mcap'))

    def test_round_trip_and_changed_source(self):
        folder, profile = read_profile(SOURCE / 'config/pour_fixed_shake.yaml')
        source = (folder / profile.source).read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / profile.source).parent.mkdir(parents=True)
            (root / profile.source).write_bytes(source)
            write_motion(root, profile, source, self.new)
            self.assertEqual(read_motion(root, profile), self.new)
            (root / profile.source).write_bytes(source + b'\n')
            with self.assertRaisesRegex(ValueError, 'Regenerate'):
                read_motion(root, profile)

    def test_rejects_invalid_recipe(self):
        _, profile = read_profile(SOURCE / 'config/pour_fixed_shake.yaml')
        for changes in (dict(cycles=0), dict(half_ms=491), dict(speed=1.2),
                        dict(tip_angle_deg=181), dict(stroke_m=[0, .01])):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                replace(profile, **changes)

    def test_refuses_duplicate_shake(self):
        with self.assertRaises(ValueError):
            derive(self.new, None, read_profile(SOURCE / 'config/pour_fixed_shake.yaml')[1])


if __name__ == '__main__':
    unittest.main()
