import math
import os
import unittest

from ffw_pick.config import ArmConfig, from_file, PickConfig
from ffw_pick.kinematics import Chain, link_boxes
from ffw_pick.pick_moveit import (
    basket_boxes, box_gaps, joint_path, past_limits, path_gap, raise_joints, raised_path)
import numpy as np

from test_wall_order import BASKET, TASK

HERE = os.path.dirname(__file__)
CONFIG = os.path.join(HERE, '..', 'config')
JOINTS = [f'arm_r_joint{i}' for i in range(1, 8)]
START = dict(zip(JOINTS, (1.05, 0.0, 0.0, -2.27, 0.0, 0.35, 0.0)))
GOAL = dict(zip(JOINTS, (0.4, -0.3, 0.2, -1.9, 0.3, 0.5, 0.4)))

# wrist -> tcp (fixed), wrist -> finger (revolute) and its mimic twin, one box each
GRIPPER = """<robot name="g"><link name="wrist"/><link name="tcp"/>
<link name="right"><collision><origin xyz="0 0.02 0.05" rpy="0 0 0"/>
  <geometry><box size="0.02 0.01 0.1"/></geometry></collision></link>
<link name="left"><collision><origin xyz="0 -0.02 0.05" rpy="0 0 0"/>
  <geometry><box size="0.02 0.01 0.1"/></geometry></collision></link>
<joint name="tcp_joint" type="fixed"><parent link="wrist"/><child link="tcp"/>
  <origin xyz="0 0 0.1" rpy="0 0 0"/></joint>
<joint name="grip" type="prismatic"><parent link="wrist"/><child link="right"/>
  <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
<joint name="twin" type="prismatic"><parent link="wrist"/><child link="left"/>
  <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
  <mimic joint="grip" multiplier="-1" offset="0.001"/></joint></robot>"""


def arm_chain():
    with open(os.path.join(HERE, 'arm_r.urdf')) as f:
        return Chain(f.read(), 'base_link', 'gripper_r_tcp')


class TestLinkBoxes(unittest.TestCase):

    def test_boxes_in_the_tcp_frame_with_the_mimic_joint(self):
        groups = link_boxes(GRIPPER, 'wrist', 'tcp', ('right', 'left'), {'grip': 0.004})
        self.assertEqual(len(groups), 1)
        rotation, centers, halves = groups[0]
        np.testing.assert_allclose(rotation, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(centers, [[0, 0.024, -0.05], [0, -0.023, -0.05]], atol=1e-12)
        np.testing.assert_allclose(halves, [[0.01, 0.005, 0.05]] * 2)

    def test_links_without_boxes(self):
        self.assertEqual(link_boxes(GRIPPER, 'wrist', 'tcp', ('tcp',), {}), [])


class TestPathGap(unittest.TestCase):

    def tcp(self, height):
        pose = np.eye(4)
        pose[:3, 3] = [0.155, 0.0, height]  # over the x+ wall
        return pose

    def test_height_over_the_wall(self):
        fingers = [(np.eye(3), np.array([[0.0, 0.0, 0.05]]), np.array([[0.005, 0.005, 0.05]]))]
        top = TASK['basket_wall_height']
        self.assertAlmostEqual(path_gap([self.tcp(top + 0.02)], fingers, BASKET, TASK), 0.02)
        self.assertAlmostEqual(path_gap([self.tcp(top + 0.1), self.tcp(top + 0.02)], fingers,
                                        BASKET, TASK), 0.02)
        self.assertLess(path_gap([self.tcp(top - 0.004)], fingers, BASKET, TASK), 0.0)

    def test_nearest_first_gives_the_least_of_all(self):
        rng = np.random.default_rng(0)
        fingers = [(np.eye(3), rng.uniform(-0.03, 0.03, (6, 3)), rng.uniform(0.002, 0.01, (6, 3)))]
        poses = []
        for _ in range(30):
            pose = np.eye(4)
            pose[:3, 3] = rng.uniform([-0.25, -0.2, 0.05], [0.25, 0.2, 0.2])
            poses.append(pose)
        each = [path_gap([p], fingers, BASKET, TASK) for p in poses]
        self.assertAlmostEqual(path_gap(poses, fingers, BASKET, TASK), min(each))
        walls = [b for b in basket_boxes(TASK) if b[0].startswith(('wall', 'slope'))]
        for p, gap in zip(poses, each):
            full = min(box_gaps(np.array(c), r, np.array(d) / 2, p[:3, 3] + fingers[0][1],
                                np.eye(3), fingers[0][2]).min() for _, d, c, r in walls)
            self.assertAlmostEqual(gap, full)

    def test_only_walls_count(self):
        names = [b[0] for b in basket_boxes(TASK)]
        self.assertIn('floor', names)
        fingers = [(np.eye(3), np.array([[0.0, 0.0, 0.05]]), np.array([[0.005, 0.005, 0.05]]))]
        pose = np.eye(4)  # center of the basket, tip on the floor
        pose[2, 3] = TASK['floor_height']
        self.assertGreater(path_gap([pose], fingers, BASKET, TASK), 0.05)


class TestRaisedPath(unittest.TestCase):

    def test_ends_kept_and_middle_lifted(self):
        chain = arm_chain()
        states = raised_path(chain, JOINTS, START, GOAL, 0.03, 0.05)
        direct = joint_path(JOINTS, START, GOAL)
        self.assertEqual(len(states), len(direct))
        for n in JOINTS:
            self.assertAlmostEqual(states[-1][n], GOAL[n])
            self.assertLess(abs(states[0][n] - direct[0][n]), 0.002)
        half = len(direct) // 2 - 1 if len(direct) % 2 == 0 else len(direct) // 2
        rise = chain.fk(states[half])[2, 3] - chain.fk(direct[half])[2, 3]
        self.assertAlmostEqual(rise, 0.03, delta=0.001)

    def test_zero_is_the_direct_path(self):
        self.assertEqual(raised_path(arm_chain(), JOINTS, START, GOAL, 0.0, 0.05),
                         joint_path(JOINTS, START, GOAL))

    def test_raise_keeps_the_rotation(self):
        chain = arm_chain()
        change = raise_joints(chain, JOINTS, GOAL, 0.03)
        a = chain.fk(GOAL)
        b = chain.fk({n: GOAL[n] + d for n, d in zip(JOINTS, change)})
        np.testing.assert_allclose(b[:3, 3] - a[:3, 3], [0, 0, 0.03], atol=2e-4)
        np.testing.assert_allclose(b[:3, :3], a[:3, :3], atol=5e-4)

    def test_joint_starting_at_its_limit_is_not_used(self):
        chain = arm_chain()
        low, high = chain.limits('arm_r_joint2')
        self.assertLess(min(START['arm_r_joint2'] - low, high - START['arm_r_joint2']), 0.05)
        states = raised_path(chain, JOINTS, START, GOAL, 0.03, 0.05)
        direct = joint_path(JOINTS, START, GOAL)
        for s, d in zip(states, direct):
            self.assertAlmostEqual(s['arm_r_joint2'], d['arm_r_joint2'])

    def test_out_of_reach(self):
        self.assertIsNone(raise_joints(arm_chain(), JOINTS, GOAL, 2.0))


class TestPastLimits(unittest.TestCase):

    def test_only_nearer_than_the_direct_path(self):
        chain = arm_chain()
        low, high = chain.limits('arm_r_joint2')
        at = dict(START, arm_r_joint2=high)  # the direct path may start at its limit
        self.assertEqual(past_limits(chain, JOINTS, [at], [at], 0.05), '')
        over = dict(START, arm_r_joint2=high + 0.01)
        self.assertEqual(past_limits(chain, JOINTS, [over], [at], 0.05), 'arm_r_joint2')
        near = dict(START, arm_r_joint2=high - 0.03)
        free = dict(START, arm_r_joint2=high - 0.2)
        self.assertEqual(past_limits(chain, JOINTS, [near], [free], 0.05), 'arm_r_joint2')
        self.assertEqual(past_limits(chain, JOINTS, [free], [near], 0.05), '')


class TestSettings(unittest.TestCase):

    def test_pick_yaml(self):
        pick = from_file(PickConfig, os.path.join(CONFIG, 'pick.yaml'))
        self.assertEqual(pick.rim_margin, 0.010)
        self.assertEqual(pick.rim_raises, (0.03, 0.05, 0.0))
        arm = from_file(ArmConfig, os.path.join(CONFIG, 'arm_r.yaml'))
        self.assertEqual(list(arm.arm_joints), JOINTS)

    def test_heights_are_not_negative(self):
        pick = from_file(PickConfig, os.path.join(CONFIG, 'pick.yaml'))
        self.assertTrue(all(h >= 0 and math.isfinite(h) for h in pick.rim_raises))


if __name__ == '__main__':
    unittest.main()
