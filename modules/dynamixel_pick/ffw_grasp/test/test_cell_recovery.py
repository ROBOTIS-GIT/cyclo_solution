import math
import unittest

import numpy as np

from ffw_grasp.cell_recovery import (
    CellBox,
    SeparationPlan,
    basket_base_frame,
    is_cluster_blocked,
    plan_separation,
)
from ffw_grasp.grasp_planner import (
    LYING_BLOCKED,
    Basket,
    Candidate,
    FingerSpace,
    Grasp,
    GraspParams,
    Target,
)


def make_params():
    return GraspParams(
        floor_height=0.007,
        basket_height=0.037,
        basket_wall_height=0.037,
        basket_slope_height=0.027,
        basket_inner_top=(0.300, 0.220),
        basket_inner_floor=(0.2523, 0.1723),
        finger_tip=0.005,
        finger_thick=0.020,
        taper_height=0.030,
        finger_max=0.025,
        finger_width=0.015,
        finger_width_root=0.025,
    )


def make_cell(cell_id, x, y, yaw_deg=0.0, length=0.0465, width=0.034, top_height=0.0355,
              pose='lying', stable=True):
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    frame = np.array([[c, -s], [s, c]], dtype=float)
    return CellBox(
        cell_id=cell_id,
        center=np.array([x, y], dtype=float),
        frame=frame,
        half_size=np.array([length / 2.0, width / 2.0], dtype=float),
        top_height=top_height,
        pose_label=pose,
        stable=stable,
    )


class TestPlanSeparation(unittest.TestCase):
    def setUp(self):
        self.params = make_params()
        self.origin = np.array([0.45, -0.22, 0.72])
        # Basket +x = base +Y (camera left), +y = base -X (camera bottom), +z = up
        self.rot = np.array([
            [0.0, -1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ])

    def test_center_cluster_prefers_broad_eccentric_pair_with_wall_margin(self):
        # 2x2 cluster near basket center
        cells = [
            make_cell(1, -0.025, -0.019),
            make_cell(2, 0.025, -0.019),
            make_cell(3, -0.025, 0.019),
            make_cell(4, 0.025, 0.019),
        ]
        plan = plan_separation(cells, self.origin, self.rot, self.params)
        self.assertTrue(plan.ok)
        top = plan.candidates[0]
        self.assertTrue(top.is_broad)
        self.assertLess(top.offset * top.angle_deg, 0)
        self.assertGreaterEqual(top.wall_clearance, 0.010)
        self.assertGreaterEqual(top.neighbor_clearance, 0.010)

    def test_left_top_vs_left_bottom_adapt_push_direction_to_open_space(self):
        # Basket +x = camera left, -y = camera top, +y = camera bottom
        left_top = [
            make_cell(1, 0.095, -0.062),
            make_cell(2, 0.045, -0.062),
            make_cell(3, 0.095, -0.024),
            make_cell(4, 0.045, -0.024),
        ]
        left_bottom = [
            make_cell(1, 0.095, 0.062),
            make_cell(2, 0.045, 0.062),
            make_cell(3, 0.095, 0.024),
            make_cell(4, 0.045, 0.024),
        ]
        plan_top = plan_separation(left_top, self.origin, self.rot, self.params)
        plan_bot = plan_separation(left_bottom, self.origin, self.rot, self.params)
        self.assertTrue(plan_top.ok)
        self.assertTrue(plan_bot.ok)
        c_top = plan_top.candidates[0]
        c_bot = plan_bot.candidates[0]
        # Left-top cluster (flush to left & top walls) stays clear of walls and pushes right (-x_b)
        # into open basket interior.
        self.assertGreater(c_top.start_xy[1], -0.075)
        self.assertGreaterEqual(c_top.wall_clearance, 0.015)
        self.assertLess(c_top.end_xy[0], c_top.start_xy[0] - 0.010)  # pushes right (-x_b = toward center)
        # Left-bottom cluster pushes right (-x_b) from the mirrored Y side.
        self.assertLess(c_bot.start_xy[1], 0.075)
        self.assertGreaterEqual(c_bot.wall_clearance, 0.015)
        self.assertLess(c_bot.end_xy[0], c_bot.start_xy[0] - 0.010)
        # Entry/end Y positions should mirror across y=0 for symmetric clusters.
        self.assertAlmostEqual(c_top.start_xy[1], -c_bot.start_xy[1], places=4)
        self.assertAlmostEqual(c_top.end_xy[1], -c_bot.end_xy[1], places=4)

    def test_left_cluster_with_wall_room_pushes_from_wall_side_toward_center(self):
        # Cluster on the left side (+x_b ~ 65 mm) with safe space between it and the left wall
        # (inner rim at +150 mm, floor edge at +126 mm). Must push from wall side (+x) to center (-x).
        cells = [
            make_cell(1, 0.070, -0.019),
            make_cell(2, 0.070, 0.019),
            make_cell(3, 0.020, 0.0),
        ]
        plan = plan_separation(cells, self.origin, self.rot, self.params)
        self.assertTrue(plan.ok)
        best = plan.candidates[0]
        self.assertGreaterEqual(best.wall_clearance, 0.015)
        # Start on the wall side (larger +x), end closer to basket center (smaller x).
        self.assertLess(best.end_xy[0], best.start_xy[0] - 0.015)

    def test_second_attempt_avoids_repeating_the_same_push(self):
        cells = [
            make_cell(1, 0.070, -0.019),
            make_cell(2, 0.070, 0.019),
            make_cell(3, 0.020, 0.0),
        ]
        first_plan = plan_separation(cells, self.origin, self.rot, self.params)
        first = first_plan.candidates[0]
        first_dir = (first.end_xy - first.start_xy) / first.length
        second_plan = plan_separation(
            cells, self.origin, self.rot, self.params,
            previous_push=(first.start_xy, first_dir),
        )
        second = second_plan.candidates[0]
        second_dir = (second.end_xy - second.start_xy) / second.length
        same_spot = (np.linalg.norm(second.start_xy - first.start_xy) < 0.020
                     and float(np.dot(second_dir, first_dir)) > 0.85)
        self.assertFalse(same_spot)

    def test_unstable_track_blocks_descent_but_is_not_chosen_as_target(self):
        # Cell #3 is unstable (few frames) sitting right next to cell #1's +y face
        cells = [
            make_cell(1, 0.0, 0.0, stable=True),
            make_cell(2, -0.050, 0.0, stable=True),
            make_cell(3, 0.0, 0.038, stable=False),
        ]
        plan = plan_separation(cells, self.origin, self.rot, self.params)
        self.assertTrue(plan.ok)
        for cand in plan.candidates:
            self.assertNotEqual(cand.cell_id, 3)
            # Start point must clear unstable cell #3
            gap_to_3 = np.linalg.norm(cand.start_xy - cells[2].center)
            self.assertGreater(gap_to_3, 0.025)

    def test_two_cell_and_standing_mixed_cluster_is_supported(self):
        cells = [
            make_cell(1, 0.070, 0.0, pose='lying'),
            make_cell(2, 0.020, 0.0, length=0.034, width=0.034, top_height=0.053, pose='standing'),
        ]
        plan = plan_separation(cells, self.origin, self.rot, self.params)
        self.assertTrue(plan.ok)
        hover, start, end = plan.candidate_base_points(plan.candidates[0])
        self.assertGreater(hover[2], start[2] + 0.05)
        self.assertAlmostEqual(start[2], end[2], places=6)

    def test_json_round_trip(self):
        cells = [make_cell(1, 0.05, -0.02), make_cell(2, 0.0, -0.02)]
        plan = plan_separation(cells, self.origin, self.rot, self.params, stamp_ns=123456)
        self.assertTrue(plan.ok)
        restored = SeparationPlan.from_dict(plan.to_dict())
        self.assertEqual(restored.stamp_ns, 123456)
        self.assertEqual(len(restored.candidates), len(plan.candidates))
        np.testing.assert_allclose(restored.candidates[0].start_xy, plan.candidates[0].start_xy)
        np.testing.assert_allclose(restored.candidates[0].end_xy, plan.candidates[0].end_xy)

    def test_basket_base_frame_orthogonal(self):
        basket = Basket(np.array([0.0, 0.0, 0.3]), np.array([1.0, 0.0, 0.0]), 0.32, 0.24, '')
        origin, rot = basket_base_frame(
            basket, np.array([0.0, 0.0, -1.0]), np.eye(3), np.array([0.4, -0.2, 1.0]), self.params)
        np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-6)
        self.assertAlmostEqual(float(np.linalg.det(rot)), 1.0, places=6)
        self.assertEqual(origin.shape, (3,))


class TestClusterBlockedClassification(unittest.TestCase):
    def _grasp(self, reason, blocked=0, neighbor=0.0, chosen=None):
        cand = Candidate(
            name='A', close_axis=np.array([1.0, 0.0, 0.0]), grip=0.034, opening=0.058,
            blocked=blocked, reason=reason, y_axis=np.array([0.0, 1.0, 0.0]), wrist_turn=0.0,
            tilt=0.0, z_axis=np.array([0.0, 0.0, 1.0]), lean=np.array([-1.0, 0.0, 0.0]),
            lean_base=np.array([-1.0, 0.0, 0.0]), tip_height=0.02,
            space=FingerSpace(height=neighbor),
        )
        t = Target(100.0, 100.0, 40.0, 30.0, 0.0, math.pi, 'lying', 0.035, 0.9)
        return Grasp(t, np.array([0.0, 0.0, -1.0]), np.zeros(3), np.array([1.0, 0.0, 0.0]),
                     0.0465, 0.034, 0.02, 0.72, [cand], chosen, reason)

    def test_lying_blocked_cluster_is_classified(self):
        g1 = self._grasp(LYING_BLOCKED)
        g2 = self._grasp(LYING_BLOCKED)
        self.assertTrue(is_cluster_blocked([g1, g2], total_ranked=2, skipped_count=0))

    def test_single_cell_or_all_skipped_or_wall_only_is_not_cluster_blocked(self):
        g_wall = self._grasp('wall blocks fingers', blocked=20)
        g_lying = self._grasp(LYING_BLOCKED)
        self.assertFalse(is_cluster_blocked([g_lying], total_ranked=1, skipped_count=0))
        self.assertFalse(is_cluster_blocked([g_lying], total_ranked=2, skipped_count=2))
        self.assertFalse(is_cluster_blocked([g_wall, g_wall], total_ranked=2, skipped_count=0))


if __name__ == '__main__':
    unittest.main()
