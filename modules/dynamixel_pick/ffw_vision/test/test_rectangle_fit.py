from dataclasses import replace
import math
import unittest

from box_scene import BoxScene
from ffw_vision.hybrid_detector import detect_hybrid, HybridParams, OBB, RECT, SEG
from ffw_vision.obb_detector import on_plane_px
from ffw_vision.seg_detector import plane_axes
import numpy as np
from test_seg_detector import grow, K

LEGACY = HybridParams(face_long=0.0465, face_mid=0.034, face_short=0.0285, report_face_size=True,
                      standing_min_height=0.044, silhouette_margin=0.10)
FIT = replace(LEGACY, hybrid_orientation_method='rectangle_fit')


def detect(scene, turn_deg=0.0, params=FIT, segments=None, grow_box=1.1, timings=None):
    """(object 0, its debug dict, error of its long side on the plane in deg [-90, 90))."""
    if segments is None:
        segments = [(grow(m, 1), 0.9) for m in scene.masks if m.any()]
    debug = []
    objects, (n, plane_d) = detect_hybrid(
        scene.color, scene.depth, K, scene.d, segments,
        [(scene.corners(0, turn_deg, grow_box), 0.9)], params, debug=debug, timings=timings)
    (obj,), a, b = objects, *plane_axes(n)
    tip = (obj.u + 10 * math.cos(obj.angle), obj.v + 10 * math.sin(obj.angle))
    center, tip = on_plane_px([(obj.u, obj.v), tip], K, scene.d, n, plane_d, obj.plane_height)
    axis, truth = tip - center, scene.boxes[0][1]
    turn = math.degrees(math.atan2(axis @ b, axis @ a) - math.atan2(truth @ b, truth @ a))
    return obj, debug[0], (turn + 90) % 180 - 90


def standing_error(error):
    return abs((error + 45) % 90 - 45)


class TestRectangleFit(unittest.TestCase):

    def check(self, scene, limit, up, **kwargs):
        obj, info, error = detect(scene, **kwargs)
        self.assertEqual(obj.angle_source, RECT)
        self.assertEqual(obj.pose_label, 'standing' if up == 'long' else 'lying')
        self.assertLess(standing_error(error) if up == 'long' else abs(error), limit)
        return obj, info

    def test_all_directions_standing_and_lying(self):
        for up in ('long', 'mid', 'short'):
            for deg in (0, 14, 45, 80, 100, 137, 171):
                with self.subTest(up=up, deg=deg):
                    self.check(BoxScene([(0.0, 0.0, deg, up)]), 5, up, turn_deg=4)

    def test_box_turned_45_with_a_diagonal_marking(self):
        for up in ('long', 'mid', 'short'):
            with self.subTest(up=up):
                scene = BoxScene([(0.0, 0.0, 14, up)], stripes_deg=45)
                self.check(scene, 5, up, turn_deg=45)
                _, _, error = detect(scene, 45, LEGACY)
                self.assertGreater(standing_error(error), 10)  # what the fit is for

    def test_neighbor_and_partly_hidden(self):
        for up in ('long', 'mid'):
            for name, other in (('beside', (0.035, 0.0, 14, 'mid')),
                                ('in front', (0.0, 0.036, 60, 'long'))):
                with self.subTest(up=up, other=name):
                    scene = BoxScene([(0.0, 0.0, 14, up), other])
                    self.check(scene, 8, up, turn_deg=5)

    def test_noisy_depth_with_holes(self):
        for up in ('long', 'mid'):
            for seed in range(4):
                with self.subTest(up=up, seed=seed):
                    scene = BoxScene([(0.0, 0.0, 30, up)], noise=0.003, holes=0.35, seed=seed)
                    self.check(scene, 8, up, turn_deg=5)

    def test_tilted_box_keeps_its_long_side(self):
        for deg in (30, 120):
            with self.subTest(deg=deg):
                _, _, error = detect(BoxScene([(0.0, 0.0, deg, 'mid', 10)]))
                self.assertLess(abs(error), 20)

    def test_good_legacy_result_stays_good(self):
        for deg in (10, 37, 65, 120):
            with self.subTest(deg=deg):
                scene = BoxScene([(0.01, 0.0, deg, 'mid')], noise=0.001)
                obj, _, before = detect(scene, 0, LEGACY)
                self.assertEqual(obj.angle_source, SEG)
                _, _, after = detect(scene, 0)
                self.assertLess(abs(after), max(abs(before), 3.0) + 1.0)

    def test_lines_on_the_basket_do_not_count(self):
        # the rim right behind a cell at the wall pulled real cells parallel to the wall
        scene = BoxScene([(0.0, 0.0, 35, 'long')])
        for segments in (None, []):
            with self.subTest(mask=segments is None):
                clean = BoxScene([(0.0, 0.0, 35, 'long')])
                _, before, _ = detect(clean, segments=segments)
                row = round(scene.corners()[:, 1].max()) + 1
                line = np.zeros_like(scene.masks[0])
                line[row:row + 3, 100:330] = True
                clean.color[line & ~grow(scene.masks[0], 4)] = (100, 50, 0)  # dark, still blue
                _, after, _ = detect(clean, segments=segments)
                self.assertAlmostEqual(after['rect_fit'].edge, before['rect_fit'].edge, places=6)

    def test_without_a_mask(self):
        _, info = self.check(BoxScene([(0.0, 0.0, 14, 'long')]), 5, 'long', turn_deg=45,
                             segments=[])
        self.assertTrue(math.isnan(info['rect_fit'].mask))

    def test_mask_dropped_by_detect_seg_is_still_used(self):
        # a cell hiding the basket rim cuts the basket outline: no seg partner, the mask is fine
        scene = BoxScene([(0.0, 0.0, 14, 'long')])
        ys, xs = np.nonzero(scene.masks[0])
        rows = np.s_[ys.min() - 3:ys.max() + 4, xs.min() - 3:]
        cut = scene.color[rows]
        cut[~scene.masks[0][rows]] = (230, 220, 210)
        self.assertEqual(detect(scene, 0, LEGACY)[0].angle_source, OBB)
        _, info = self.check(scene, 8, 'long')
        self.assertGreater(info['rect_fit'].mask, 0.7)

    def test_legacy_direction_kept_without_evidence(self):
        scene = BoxScene([(0.0, 0.0, 14, 'long')])
        for name, params in (('no edges', replace(FIT, edge_min_px=10 ** 6)),
                             ('never sure', replace(FIT, rect_min_confidence=2.0)),
                             ('no known size', replace(FIT, face_long=0.0)),
                             ('two objects', replace(FIT, box_max_length=0.01))):
            with self.subTest(name):
                old, _, _ = detect(scene, 5, replace(params, hybrid_orientation_method='legacy'))
                obj, _, _ = detect(scene, 5, params)
                self.assertEqual((obj.angle_source, obj.angle), (old.angle_source, old.angle))
        scene.depth[scene.masks[0]] = math.nan  # no top height at all: no object, as before
        objects, _ = detect_hybrid(scene.color, scene.depth, K, scene.d, [],
                                   [(scene.corners(), 0.9)], FIT)
        self.assertEqual(objects, [])

    def test_center_height_and_period_as_legacy(self):
        for up in ('long', 'mid'):
            with self.subTest(up=up):
                scene = BoxScene([(0.0, 0.0, 14, up)])
                timings = {}
                old, _, _ = detect(scene, 5, LEGACY, timings=timings)
                self.assertNotIn('rect_fit', timings)
                new, info, _ = detect(scene, 5, timings=timings)
                self.assertIn('rect_fit', timings)
                for name in ('u', 'v', 'plane_height', 'pose_label', 'angle_period', 'length_m',
                             'width_m', 'score', 'ambiguous'):
                    self.assertEqual(getattr(new, name), getattr(old, name), name)
                self.assertEqual(info['legacy_source'], old.angle_source)

    def test_unknown_method_is_rejected(self):
        with self.assertRaises(ValueError):
            HybridParams(hybrid_orientation_method='rect')


if __name__ == '__main__':
    unittest.main()
