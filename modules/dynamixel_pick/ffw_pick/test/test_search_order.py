import math
import unittest

from ffw_pick.pick_moveit import plan_kind, search_tiers, summary_line, wall_order
import numpy as np


def yaw(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class TestSearchTiers(unittest.TestCase):

    def test_normal_by_turn_then_backups_in_given_order(self):
        options = [{'rotation': yaw(40), 'backup': False}, {'rotation': yaw(10), 'backup': False},
                   {'rotation': yaw(5), 'backup': True}, {'rotation': yaw(60), 'backup': True}]
        upright, rolled = search_tiers(options, np.eye(3))
        turns = [e[0] for e in upright]
        self.assertEqual({e[1] for e in upright}, {0, 1})
        self.assertEqual(turns, sorted(turns))
        self.assertEqual([e[1] for e in upright][0], 1)
        # backups keep ffw_grasp's order, both yaws each
        self.assertEqual([(e[1], e[2]) for e in rolled], [(2, False), (2, True), (3, False),
                                                          (3, True)])
        # rows without the flag are normal
        self.assertEqual(len(search_tiers([{'rotation': yaw(0)}], np.eye(3))[0]), 2)

    def test_neighbor_state_order_survives_the_search(self):
        # ffw_grasp's list (2026-12-16): FREE normal options, then backups narrow FREE, UNKNOWN,
        # OCCUPIED, roll. search_approach: search_tiers, then wall_order inside each tier
        options = [{'rotation': yaw(30), 'backup': False, 'label': 'free far'},
                   {'rotation': yaw(5), 'backup': False, 'label': 'free near'},
                   {'rotation': yaw(2), 'backup': True, 'label': 'narrow free'},
                   {'rotation': yaw(80), 'backup': True, 'label': 'unknown'},
                   {'rotation': yaw(70), 'backup': True, 'label': 'unknown wall'},
                   {'rotation': yaw(0), 'backup': True, 'label': 'occupied'},
                   {'rotation': yaw(1), 'backup': True, 'label': 'roll'}]
        normal, backups = search_tiers(options, np.eye(3))
        gaps = {4: -0.004}  # 'unknown wall' overlaps a basket wall in the box model
        normal, _ = wall_order(normal, gaps)
        backups, clear = wall_order(backups, gaps)
        # normal by TCP turn (both yaws each); backups keep the state order, not the turn
        self.assertEqual([options[e[1]]['label'] for e in normal][::2], ['free near', 'free far'])
        self.assertEqual([options[e[1]]['label'] for e in backups][::2],
                         ['narrow free', 'unknown', 'occupied', 'roll', 'unknown wall'])
        self.assertEqual(clear, 8)  # the wall one goes last whatever its state (user 12-16)


class TestRecovery(unittest.TestCase):

    def test_plan_kind(self):
        self.assertEqual(plan_kind('empty: 10 frames: no object in any frame'), 'empty')
        self.assertEqual(plan_kind('objects: 10 frames: 2 objects, none graspable: #1 ...'),
                         'objects')
        self.assertEqual(plan_kind("unsure: 10 frames: objects seen but none usable"), 'unsure')
        self.assertEqual(plan_kind('skipped: 10 frames: 1 objects, none graspable: #1 skipped'),
                         'skipped')
        # older ffw_grasp (no kind) and anything unknown: plan the same view again
        self.assertEqual(plan_kind('10 frames: only 4 of 4 frames agree'), 'view')
        self.assertEqual(plan_kind(''), 'view')

    def test_summary_line(self):
        line = summary_line({'cycle': 4, 'picked': 3, 'switch': 1}, 'basket empty')
        self.assertIn('4 cycles, 3 picked, 0 empty fingers, 1 other objects', line)
        self.assertTrue(line.endswith('ended: basket empty'))


if __name__ == '__main__':
    unittest.main()
