import math
import unittest

from ffw_pick.pick_moveit import basket_boxes, box_gaps, path_gap, wall_gap, wall_order
import numpy as np

# dynamixel_top_grasp.yaml + robot_calibration.yaml values (2026-11-20, v2 35 mm basket)
TASK = {'basket_length': 0.32, 'basket_width': 0.24, 'basket_height': 0.035,
        'basket_wall': 0.010, 'floor_height': 0.005, 'basket_inner_top': [0.300, 0.220],
        'basket_inner_floor': [0.2523, 0.1723], 'basket_wall_height': 0.035,
        'basket_slope_height': 0.025,
        'basket_wall_margin': 0.0, 'table_margin': 0.0, 'table_thick': 0.04,
        'tip_below_end_effector': 0.0, 'finger_tip': 0.005, 'finger_thick': 0.025,
        'taper_height': 0.030, 'finger_max': 0.030, 'finger_width': 0.015,
        'finger_width_root': 0.025, 'hover_height': 0.10}
BASKET = (np.zeros(3), np.eye(3))
FINGERS = [(np.eye(3), np.array([[0., y, .025] for y in (.035, -.035)]),
            np.array([[.008, .005, .025]] * 2))]


def yaw(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def option(x, y, opening=0.06, rotation=np.eye(3)):
    position = np.array([x, y, 0.025])  # tip 2 cm above the floor
    return {'position': position, 'rotation': rotation, 'opening': opening,
            'hover': position + TASK['hover_height'] * rotation[:, 2]}


def inner_face(task, name):
    """(low end, high end, angle from horizontal deg) of a basket box's inner face center line."""
    dims, center, rotation = next(b[1:] for b in basket_boxes(task) if b[0] == name)
    face = np.array(center) - rotation[:, 0] * dims[0] / 2
    along = rotation[:, 2] * dims[2] / 2
    return face - along, face + along, 90 - math.degrees(math.acos(abs(rotation[2, 2])))


class TestBasketBoxes(unittest.TestCase):

    def test_v2_drawing_section(self):
        low, high, angle = inner_face(TASK, 'wall_x+')
        np.testing.assert_allclose(low, [0.15, 0, 0.005], atol=1e-9)
        np.testing.assert_allclose(high, [0.15, 0, 0.035], atol=1e-9)
        self.assertAlmostEqual(angle, 90.0)
        low, high, angle = inner_face(TASK, 'slope_y-')
        np.testing.assert_allclose(low, [0, -0.08615, 0.005], atol=1e-9)
        np.testing.assert_allclose(high, [0, -0.11, 0.025], atol=1e-9)
        self.assertAlmostEqual(angle, 40.0, places=0)

    def test_outer_face_stays_with_margin(self):
        task = dict(TASK, basket_wall_margin=0.002)
        dims, center, _ = next(b[1:] for b in basket_boxes(task) if b[0] == 'wall_y+')
        self.assertAlmostEqual(center[1] - dims[0] / 2, 0.108)  # inner face 2 mm in
        self.assertAlmostEqual(center[1] + dims[0] / 2, 0.12)  # outer size unchanged

    def test_far_margin_only_on_the_far_side(self):
        task = dict(TASK, basket_far_margin=0.008)
        plain = {b[0]: b for b in basket_boxes(task)}  # no rotation: unchanged
        self.assertEqual(plain['wall_y-'][1][0], TASK['basket_wall'])
        # the basket is measured at yaw +90 or -90 for the same placement: far = base +x
        for deg, far in ((90, 'y-'), (-90, 'y+'), (0, 'x+')):
            boxes = {b[0]: b for b in basket_boxes(task, yaw(deg))}
            for name, box in boxes.items():
                thick = name in (f'wall_{far}', f'slope_{far}')
                self.assertAlmostEqual(box[1][0] - plain[name][1][0], 0.008 if thick else 0.0)
                outer = np.array(box[2]) + box[3][:, 0] * box[1][0] / 2
                np.testing.assert_allclose(outer, np.array(plain[name][2])
                                           + plain[name][3][:, 0] * plain[name][1][0] / 2,
                                           atol=1e-12)  # outer face kept


class TestBoxGaps(unittest.TestCase):

    def test_apart_overlapping_and_turned(self):
        half = np.full(3, 0.5)
        gaps = box_gaps(np.zeros(3), np.eye(3), half, [[2.0, 0, 0], [0.9, 0, 0]], np.eye(3), half)
        np.testing.assert_allclose(gaps, [1.0, -0.1])
        # b turned 45 deg reaches 0.5 * sqrt(2) along x
        x = 0.5 + 0.5 * math.sqrt(2) + 0.1
        self.assertAlmostEqual(box_gaps(np.zeros(3), np.eye(3), half, [[x, 0, 0]], yaw(45),
                                        half)[0], 0.1)


class TestWallGap(unittest.TestCase):

    def test_same_rotated_geometry_as_path(self):
        near = option(0.12, 0.0)
        near['hover'] = near['position']
        pose = np.eye(4)
        pose[:3, :3] = yaw(30)
        pose[:3, 3] = near['position']
        fingers = [(yaw(20), *FINGERS[0][1:])]
        self.assertAlmostEqual(wall_gap(near, yaw(30), 0., BASKET, TASK, fingers),
                               path_gap([pose], fingers, BASKET, TASK))

    def test_center_clear_near_wall_overlaps(self):
        self.assertGreater(wall_gap(option(0.0, 0.0), np.eye(3), 0.15, BASKET, TASK, FINGERS), 0.03)
        self.assertGreater(wall_gap(option(0.135, 0.0), np.eye(3), 0.15, BASKET, TASK, FINGERS), 0.0)
        self.assertLess(wall_gap(option(0.145, 0.0), np.eye(3), 0.15, BASKET, TASK, FINGERS), 0.0)

    def test_closing_across_the_near_wall_is_worse(self):
        along = wall_gap(option(0.0, 0.07), np.eye(3), 0.0, BASKET, TASK, FINGERS)  # closes along y
        turned = wall_gap(option(0.0, 0.07, rotation=yaw(90)), yaw(90), 0.0, BASKET, TASK, FINGERS)
        self.assertLess(along, turned)


class TestWallOrder(unittest.TestCase):

    def test_overlapping_options_last_in_their_order(self):
        entries = [(0.1, 0, False), (0.1, 0, True), (0.2, 1, False), (0.3, 2, False),
                   (0.4, 3, False)]
        ordered, clear = wall_order(entries, {0: -0.01, 1: 0.02, 2: -0.003})  # 3: no estimate
        self.assertEqual([(e[1], e[2]) for e in ordered],
                         [(1, False), (3, False), (0, False), (0, True), (2, False)])
        self.assertEqual(clear, 2)

    def test_no_gaps_keeps_the_order(self):
        entries = [(0.1, 0, False), (0.2, 1, False)]
        self.assertEqual(wall_order(entries, {}), (entries, 2))


if __name__ == '__main__':
    unittest.main()
