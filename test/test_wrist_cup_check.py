"""Offline tests of the saved-cup rim check; synthetic depth, no ROS graph or robot commands."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from wrist_cup_geometry import (
    CUP_HEIGHT,
    check_rim,
    expected_cup_depth,
    pixel_rays,
    rim_found,
    rim_state,
)

K = (240.0, 240.0, 240.0, 135.0)
SHAPE = (270, 480)
TABLE_Z = 0.745
SAVED_RIM = np.array([0.45, 0.20, TABLE_Z + CUP_HEIGHT])


def look_at(origin, target):
    """Optical frame rotation (z forward, x right, y down) looking from origin at target."""
    z = target - origin
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(z, x), z))


def box_depth(origin, rays, low, high):
    """Ray depth to an axis-aligned box (slab method); NaN where the ray misses."""
    with np.errstate(divide="ignore", invalid="ignore"):
        t0 = (low - origin) / rays
        t1 = (high - origin) / rays
    near = np.nanmax(np.minimum(t0, t1), axis=1)
    far = np.nanmin(np.maximum(t0, t1), axis=1)
    return np.where((far >= near) & (near > 0), near, np.nan)


def render(cup_rim, origin, rotation, noise=0.0015, seed=5):
    """Full-resolution depth: table, optional cup, held 30 mm cell over the saved spot."""
    rays = pixel_rays(SHAPE, K, rotation, step=1)
    depth = np.full(len(rays), np.nan)
    with np.errstate(divide="ignore", invalid="ignore"):
        table = (TABLE_Z - origin[2]) / rays[:, 2]
    depth = np.where(table > 0, table, depth)
    if cup_rim is not None:
        cup, _ = expected_cup_depth(origin, rays, cup_rim)
        depth = np.fmin(depth, cup)
    # Held cell just above the rim band (real bags: removed cup gives 0 band points).
    cell = box_depth(origin, rays, SAVED_RIM + [-0.015, -0.015, 0.012],
                     SAVED_RIM + [0.015, 0.015, 0.042])
    depth = np.fmin(depth, cell)
    depth += np.random.default_rng(seed).normal(0, noise, len(depth))
    return depth.reshape(SHAPE)


class SavedCupCheckTest(unittest.TestCase):
    # Camera above and behind the cup, like the left wrist at the release approach.
    ORIGIN = SAVED_RIM + np.array([-0.13, -0.02, 0.16])
    ROTATION = look_at(ORIGIN, SAVED_RIM)

    def check(self, cup_rim):
        depth = render(cup_rim, self.ORIGIN, self.ROTATION)
        return check_rim(depth, K, self.ROTATION, self.ORIGIN, SAVED_RIM)

    def test_unmoved_cup(self):
        result = self.check(SAVED_RIM)
        np.testing.assert_allclose(result["offset_xy"], [0.0, 0.0], atol=0.002)
        self.assertTrue(rim_found(result), result)
        self.assertEqual(rim_state(result), "FOUND", result)

    def test_moved_cup_is_located(self):
        result = self.check(SAVED_RIM + [0.020, -0.010, 0.0])
        np.testing.assert_allclose(result["offset_xy"], [0.020, -0.010], atol=0.002)
        self.assertTrue(rim_found(result), result)

    def test_far_moved_cup_sees_past_the_ring(self):
        result = self.check(SAVED_RIM + [0.094, 0.0, 0.0])
        m, f = result["ring_match"], result["ring_farther"]
        self.assertGreater(f / max(m + f, 1), 0.5, result)
        self.assertFalse(rim_found(result), result)
        self.assertEqual(rim_state(result), "ABSENT", result)

    def test_removed_cup(self):
        result = self.check(None)
        self.assertTrue(result["band_points"] == 0 or result["ring_match"] < 30, result)
        self.assertFalse(rim_found(result), result)
        self.assertEqual(rim_state(result), "ABSENT", result)


def counts(match, nearer, farther):
    return {"ring_match": match, "ring_nearer": nearer, "ring_farther": farther}


class RimStateTest(unittest.TestCase):
    def test_found_rule_is_unchanged(self):
        self.assertEqual(rim_state(counts(30, 0, 7)), "FOUND")
        self.assertEqual(rim_state(counts(47, 490, 0)), "FOUND")
        self.assertTrue(rim_found(counts(30, 0, 7)))
        self.assertFalse(rim_found(counts(29, 0, 0)))

    def test_occluded_rim_is_unclear(self):
        # Robot frames: held cell in front of the rim, nearer dominates.
        for match, farther in ((0, 0), (10, 5), (25, 10), (40, 30)):
            state = rim_state(counts(match, 490, farther))
            self.assertEqual(state, "UNCLEAR", (match, farther))
            self.assertFalse(rim_found(counts(match, 490, farther)))

    def test_table_seen_past_the_ring_is_absent(self):
        self.assertEqual(rim_state(counts(5, 10, 200)), "ABSENT")
        self.assertEqual(rim_state(counts(0, 490, 20)), "ABSENT")
        self.assertEqual(rim_state(counts(0, 490, 19)), "UNCLEAR")
        self.assertEqual(rim_state(counts(0, 0, 5), absent_min_farther=5), "ABSENT")


if __name__ == "__main__":
    unittest.main()
