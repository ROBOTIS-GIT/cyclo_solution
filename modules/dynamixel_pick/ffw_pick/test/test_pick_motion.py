import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from ffw_pick.analytic_ik import shortest_path
from ffw_pick.config import PickConfig, from_file
from ffw_pick.pick_moveit import bounded_arm, paired_yaws, pick_motion


CFG = from_file(PickConfig, Path(__file__).parents[1] / 'config' / 'pick.yaml')
JOINTS = tuple(f'J{i}' for i in range(1, 8))
START = dict.fromkeys(JOINTS, 0.)
ARM = SimpleNamespace(c=np.array([0., 0., -.3]), e=np.array([0., 0., -.25]),
                      lower=np.full(7, -2.9), upper=np.full(7, 2.9))


def segment(*angles, joint=0):
    points = []
    for i, angle in enumerate(angles):
        q = np.zeros(7)
        q[joint] = math.radians(angle)
        points.append(SimpleNamespace(positions=q, time_from_start=SimpleNamespace(sec=i, nanosec=0)))
    return SimpleNamespace(joint_trajectory=SimpleNamespace(joint_names=JOINTS, points=points))


class TestPickMotion(unittest.TestCase):
    def test_limits_relative_to_measured_start_do_not_change_urdf(self):
        now = np.array([1., -1., 0., 0., 0., 0., 0.])
        local = bounded_arm(ARM, now, CFG)
        self.assertEqual(local.upper[0], 2.9)
        self.assertEqual(local.lower[1], -2.9)
        self.assertAlmostEqual(local.lower[0], 1. - math.radians(120))
        self.assertEqual(ARM.lower[0], -2.9)

    def test_intermediate_excursion_including_ompl_segment(self):
        score, reason = pick_motion(ARM, JOINTS, START, [segment(10, 154), segment(14)], CFG)
        self.assertTrue(math.isinf(score))
        self.assertIn('J1 excursion', reason)

    def test_lift_reversal_counts_towards_travel(self):
        score, reason = pick_motion(ARM, JOINTS, START, [segment(100), segment(100, 0)], CFG)
        self.assertTrue(math.isinf(score))
        self.assertIn('J1 travel', reason)

    def test_no_shortcut_across_wrap(self):
        start = dict(START, J7=math.radians(155))
        score, _ = pick_motion(ARM, JOINTS, start, [segment(-155, joint=6)], CFG)
        self.assertTrue(math.isinf(score))

    def test_keep_elbow_and_wrist_sweep_small(self):
        shoulder, _ = pick_motion(ARM, JOINTS, START, [segment(40)], CFG)
        wrist, _ = pick_motion(ARM, JOINTS, START, [segment(40, joint=6)], CFG)
        self.assertLess(wrist, shoulder)
        self.assertTrue(math.isfinite(shoulder))

    def test_invalid_samples_and_settings(self):
        incomplete = segment(10)
        incomplete.joint_trajectory.joint_names = JOINTS[:-1]
        for traj in (segment(), incomplete, segment(math.nan)):
            self.assertTrue(math.isinf(pick_motion(ARM, JOINTS, START, [traj], CFG)[0]))
        for value in (0., -1., 181., math.nan):
            with self.assertRaises(ValueError):
                replace(CFG, max_excursion_deg=value)

    def test_compare_both_yaws_before_switching_option(self):
        entries = [(0., 1, False), (.1, 2, True), (2., 2, False), (3., 1, True)]
        self.assertEqual(paired_yaws(entries), [entries[i] for i in [0, 3, 1, 2]])

    def test_mean_cost_prefers_less_total_rotation_but_keeps_jump_limit(self):
        layers = [(np.array([[.1] * 7, [.11] + [0.] * 6]), None)]
        start = np.zeros(7)
        self.assertEqual(shortest_path(layers, start, .15)[0], [0])
        self.assertEqual(shortest_path(layers, start, .15, mean_weight=1.)[0], [1])
        self.assertIsNone(shortest_path(layers, start, .09, fixed=True, mean_weight=1.)[0])
