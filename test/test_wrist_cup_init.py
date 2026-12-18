"""Offline tests of the initial-pose cup rim search; synthetic depth, no ROS graph or robot commands."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_wrist_cup_check import box_depth, look_at
from wrist_cup_geometry import expected_cup_depth, pixel_rays, table_cup_rim

K = (240.0, 240.0, 240.0, 135.0)
SHAPE = (270, 480)
TABLE_Z = 0.725
CUP_HEIGHT = 0.135
NEAR, FAR = 0.15, 0.6
WORKSPACE = [0.25, 0.9, -0.1, 0.6]
RIM = np.array([0.45, 0.20, TABLE_Z + CUP_HEIGHT])
# Left wrist at the initial pose: above and behind the cup, about 0.37 m from the rim.
ORIGIN = np.array([0.20, 0.25, TABLE_Z + 0.40])
ROTATION = look_at(ORIGIN, RIM)
# Cup-height object whose front is at ~0.56 m and back past the 0.6 m depth limit.
CLIPPED_BOX = (np.array([0.79, 0.26, TABLE_Z]), np.array([0.87, 0.36, TABLE_Z + 0.17]))
# Cup-sized object fully inside the depth range: a real second candidate.
FULL_BOX = (np.array([0.55, 0.40, TABLE_Z]), np.array([0.63, 0.48, TABLE_Z + 0.15]))


def render(boxes, noise=0.0015, seed=5, rims=(RIM,)):
    """Full-resolution depth: table, a cup at each rim, and the given boxes."""
    rays = pixel_rays(SHAPE, K, ROTATION, step=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        table = (TABLE_Z - ORIGIN[2]) / rays[:, 2]
    depth = np.where(table > 0, table, np.nan)
    for rim in rims:
        cup, _ = expected_cup_depth(ORIGIN, rays, rim)
        depth = np.fmin(depth, cup)
    for low, high in boxes:
        depth = np.fmin(depth, box_depth(ORIGIN, rays, low, high))
    depth += np.random.default_rng(seed).normal(0, noise, len(depth))
    return depth.reshape(SHAPE)


def column(point):
    """Image column of a base-frame point."""
    camera = (point - ORIGIN) @ ROTATION
    return int(round(camera[0] / camera[2] * K[0] + K[2]))


def locate(boxes, far=FAR, rims=(RIM,), gap=None, merge_split=False):
    """gap: (first, last) image columns without depth, like the rim shadow at the view pose."""
    meters = render(boxes, rims=rims)
    if gap is not None:
        meters[:, gap[0]:gap[1] + 1] = np.nan
    with np.errstate(invalid="ignore"):
        keep = np.isfinite(meters) & (meters >= NEAR) & (meters <= FAR)
    return table_cup_rim(meters, keep, K, ROTATION, ORIGIN, TABLE_Z, CUP_HEIGHT, WORKSPACE,
                         0.045, 0.005, far=far, merge_split=merge_split)


# Depth-free columns through the cup middle: two cup-sized pieces of one cup.
SPLIT = (column(RIM) - 3, column(RIM) + 3)
# A second cup 13 cm to the side, clear of the first: two real cups.
SECOND_RIM = RIM + np.array([0.0, 0.13, 0.0])


class TableCupRimTest(unittest.TestCase):
    def test_single_cup(self):
        fit, detail, regions = locate([])
        self.assertIsNotNone(fit, detail)
        self.assertEqual(len(regions), 1)
        np.testing.assert_allclose(fit["center"][:2], RIM[:2], atol=0.006)

    def test_depth_clipped_object_is_ignored(self):
        # Without the far-limit rule the clipped slice is a second candidate.
        _, detail, _ = locate([CLIPPED_BOX], far=None)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)
        fit, detail, regions = locate([CLIPPED_BOX])
        self.assertIsNotNone(fit, detail)
        self.assertEqual(len(regions), 1)
        np.testing.assert_allclose(fit["center"][:2], RIM[:2], atol=0.006)

    def test_full_second_object_stays_ambiguous(self):
        fit, detail, _ = locate([FULL_BOX])
        self.assertIsNone(fit)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)

    def test_clipped_count_in_detail(self):
        fit, detail, _ = locate([CLIPPED_BOX, FULL_BOX])
        self.assertIsNone(fit)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)
        self.assertIn("1 depth-clipped ignored", detail)

    def test_single_cup_is_not_merged(self):
        fit, detail, regions = locate([], merge_split=True)
        self.assertIsNotNone(fit, detail)
        self.assertEqual(fit["merged"], 1)
        np.testing.assert_allclose(fit["center"][:2], RIM[:2], atol=0.006)


class SplitCupTest(unittest.TestCase):
    """Cup view: a depth shadow splits one cup into two cup-sized pieces."""

    def test_split_cup_is_ambiguous_without_merge(self):
        fit, detail, _ = locate([], gap=SPLIT)
        self.assertIsNone(fit)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)

    def test_split_cup_is_one_cup_with_merge(self):
        fit, detail, regions = locate([], gap=SPLIT, merge_split=True)
        self.assertIsNotNone(fit, detail)
        self.assertEqual(fit["merged"], 2)
        self.assertEqual(len(regions), 1)
        np.testing.assert_allclose(fit["center"][:2], RIM[:2], atol=0.006)

    def test_two_cups_stay_ambiguous_with_merge(self):
        _, detail, _ = locate([], rims=(RIM, SECOND_RIM))
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)
        fit, detail, _ = locate([], rims=(RIM, SECOND_RIM), merge_split=True)
        self.assertIsNone(fit)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)
        self.assertIn("not one cup", detail)

    def test_far_second_object_stays_ambiguous_with_merge(self):
        fit, detail, _ = locate([FULL_BOX], merge_split=True)
        self.assertIsNone(fit)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)


if __name__ == "__main__":
    unittest.main()
