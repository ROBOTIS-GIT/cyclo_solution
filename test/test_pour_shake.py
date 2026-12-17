"""Offline regression checks for the menu 8 replay variant."""

import os
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

SOURCE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SOURCE / 'scripts'))
from generate_pour_shake import (
    CYCLES, EARLY_Y, ENTRY_NS, FIELDS, HALF_NS, NS, PULL, SPEED, STROKE, TIPS,
    check_limits, derive,
)
from generate_sg2_targets import Arm


def read(name):
    params = yaml.safe_load((SOURCE / 'config' / name).read_text())['handover_demo']['ros__parameters']
    return {k.removeprefix('pour_fixed.'): v for k, v in params.items()}


class TestPourShake(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.old = read('pour_fixed_trajectory.yaml')
        cls.new = read('pour_fixed_shake.yaml')

    def test_replay(self):
        self.assertEqual(self.new, read('pour_fixed_shake_140.yaml'))
        self.check_replay(self.new, 140)

    def test_inverted_replay(self):
        self.check_replay(read('pour_fixed_shake_180.yaml'), 180)

    def check_replay(self, data, target_angle):
        profile = TIPS[target_angle]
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
            baseline = old * SPEED**order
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
        self.assertEqual(CYCLES, 2)
        tip = times.index(times[pause] + profile.duration_ns)
        turns = [times.index(times[tip] + ENTRY_NS + i * HALF_NS)
                 for i in range(2 * CYCLES - 1)]
        self.assertEqual(times[end] - times[turns[-1]], ENTRY_NS + profile.duration_ns)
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
            np.testing.assert_allclose(accel, direction * STROKE * 6 / (HALF_NS/NS)**2,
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
                self.assertAlmostEqual(delta[1], PULL[1] + EARLY_Y / 2, delta=.0002)
            else:
                expected = PULL + ([0, EARLY_Y, 0] if i == lower else 0)
                np.testing.assert_allclose(delta, expected, atol=1e-5)
            np.testing.assert_allclose(pose[:3, :3], old_pose[:3, :3], atol=1e-5)

        tipped = arm.fk(rows[0][tip, columns])
        # TCP +X follows the cup axis.
        angle = np.degrees(np.arccos(tipped[2, 0]))
        self.assertAlmostEqual(angle, target_angle, delta=.02)
        for i in (tip, *turns[::2]):
            pose = arm.fk(rows[0][i, columns])
            expected = PULL + profile.offset + (STROKE if i != tip else 0)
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

    def test_refuses_duplicate_shake(self):
        with self.assertRaises(ValueError):
            derive(self.new, None)


if __name__ == '__main__':
    unittest.main()
