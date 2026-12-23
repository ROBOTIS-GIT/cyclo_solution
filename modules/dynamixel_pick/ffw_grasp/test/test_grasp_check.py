from dataclasses import replace
import unittest

from ffw_grasp.grasp_check import grasp_shares, GraspCheckParams
import numpy as np

PARAMS = GraspCheckParams()
U0, V0, U1, V1 = PARAMS.check_roi


def image(background=0.35):
    return np.full((240, 424), background, np.float32)


class TestGraspShares(unittest.TestCase):
    def test_object_in_the_roi_is_near(self):
        depth = image()
        depth[95:150, 106:150] = 0.187
        self.assertEqual(grasp_shares(depth, PARAMS), (1.0, 1.0))

    def test_background_only_is_not_near(self):
        self.assertEqual(grasp_shares(image(0.26), PARAMS), (0.0, 1.0))

    def test_near_things_outside_the_roi_do_not_count(self):
        depth = image(0.12)
        depth[V0:V1, U0:U1] = 0.267
        self.assertEqual(grasp_shares(depth, PARAMS), (0.0, 1.0))

    def test_partly_filled_roi(self):
        depth = image()
        depth[V0:V1, U0:U1] = 0.267
        depth[V0:V0 + 5, U0:U1] = 0.187
        self.assertAlmostEqual(grasp_shares(depth, PARAMS)[0], 5 / (V1 - V0))

    def test_missing_depth_lowers_valid_not_near(self):
        depth = image(0.187)
        depth[V0:V0 + 10, U0:U1] = np.nan
        near, valid = grasp_shares(depth, PARAMS)
        self.assertEqual(near, 1.0)
        self.assertAlmostEqual(valid, 1 - 10 / (V1 - V0))

    def test_no_depth_at_all(self):
        self.assertEqual(grasp_shares(image(np.nan), PARAMS), (0.0, 0.0))

    def test_other_image_size_is_refused(self):
        with self.assertRaises(ValueError):
            grasp_shares(np.full((480, 848), 0.187, np.float32), PARAMS)

    def test_roi_outside_the_image_is_refused(self):
        with self.assertRaises(ValueError):
            grasp_shares(image(), replace(PARAMS, check_roi=(400, 110, 430, 135)))


if __name__ == '__main__':
    unittest.main()
