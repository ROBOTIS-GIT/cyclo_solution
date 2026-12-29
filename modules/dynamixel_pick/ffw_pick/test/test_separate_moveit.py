"""Analytic IK and geometric wall-clearance tests for separate_moveit (no ROS needed)."""
import math
import os
import unittest

import numpy as np

from ffw_grasp.cell_recovery import CellBox, plan_separation
from ffw_grasp.grasp_planner import GraspParams
from ffw_pick.analytic_ik import ArmIK
from ffw_pick.config import ArmConfig, PickConfig, from_file, ros_parameters
from ffw_pick.kinematics import Chain
from ffw_pick.pick_moveit import pick_result_code, plan_kind, time_path
from ffw_pick.separate_moveit import (
    CLOSED_GRIPPER_RAD,
    CLOSED_TIP_EXTENSION_M,
    OPEN_GRIPPER_RAD,
    solve_separation_push,
)

HERE = os.path.dirname(__file__)
PKG_PICK = os.path.join(HERE, '..')
PKG_GRASP = os.path.join(PKG_PICK, '..', 'ffw_grasp')
with open(os.path.join(HERE, 'arm_r.urdf')) as f:
    URDF = f.read()

ARM_CFG = from_file(ArmConfig, os.path.join(PKG_PICK, 'config', 'arm_r.yaml'))
PICK_CFG = from_file(PickConfig, os.path.join(PKG_PICK, 'config', 'pick.yaml'))
TASK = ros_parameters(os.path.join(PKG_GRASP, 'config', 'dynamixel_top_grasp.yaml'))
CALIB = ros_parameters(os.path.join(PKG_GRASP, 'config', 'robot_calibration.yaml'))
TIP_BELOW = float(CALIB.get('tip_below_end_effector', CALIB.get('tip_below', 0.0)))
ARM_Z_BIAS = float(CALIB.get('arm_z_bias', 0.0))
ARM_JOINTS = list(ARM_CFG.arm_joints)
CHAIN = Chain(URDF, ARM_CFG.base_frame, ARM_CFG.end_effector_link)
ARM = ArmIK(CHAIN, ARM_JOINTS, margin=ARM_CFG.joint_margin)
NOW = {'lift_joint': -0.1, **dict(zip(ARM_JOINTS, ARM_CFG.home))}

# Real basket pose in base_link (yaw ~ 90 deg: +x_b = base +Y [camera left], +y_b = base -X)
BASKET_ORIGIN = np.array([0.451, -0.222, 0.724])
BASKET_ROT = np.array([
    [0.0, -1.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0],
])


def grasp_params_from_task():
    return GraspParams(
        floor_height=float(TASK['floor_height']),
        basket_height=float(TASK['basket_height']),
        basket_wall_height=float(TASK['basket_wall_height']),
        basket_slope_height=float(TASK['basket_slope_height']),
        basket_inner_top=tuple(TASK['basket_inner_top']),
        basket_inner_floor=tuple(TASK['basket_inner_floor']),
        finger_tip=float(TASK['finger_tip']),
        finger_thick=float(TASK['finger_thick']),
        taper_height=float(TASK['taper_height']),
        finger_max=float(TASK['finger_max']),
        finger_width=float(TASK['finger_width']),
        finger_width_root=float(TASK['finger_width_root']),
    )


def make_cell(cell_id, x, y, yaw_deg=0.0):
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    return CellBox(
        cell_id=cell_id,
        center=np.array([x, y], dtype=float),
        frame=np.array([[c, -s], [s, c]], dtype=float),
        half_size=np.array([0.0465 / 2.0, 0.034 / 2.0], dtype=float),
        top_height=float(TASK['floor_height']) + 0.0285,
    )


class TestSeparateMoveitIK(unittest.TestCase):
    def setUp(self):
        self.params = grasp_params_from_task()

    def _assert_solves(self, cells, label):
        plan = plan_separation(cells, BASKET_ORIGIN, BASKET_ROT, self.params)
        self.assertTrue(plan.ok, f'{label}: no separation candidates ({plan.reason})')
        seen_grippers = []

        def validator(states, gripper_rad):
            seen_grippers.append(gripper_rad)
            return ''

        sol, why = solve_separation_push(
            plan, NOW, ARM, CHAIN, ARM_CFG, PICK_CFG, TIP_BELOW,
            state_validator=validator, task=TASK, arm_z_bias=ARM_Z_BIAS,
        )
        self.assertIsNotNone(sol, f'{label}: IK failed: {why}')
        self.assertIn(OPEN_GRIPPER_RAD, seen_grippers)
        self.assertIn(CLOSED_GRIPPER_RAD, seen_grippers)
        self.assertGreaterEqual(sol.wall_gap_m, 0.015)
        self.assertLessEqual(sol.max_excursion_deg, PICK_CFG.max_excursion_deg)
        # First approach state and last return state match observe pose exactly.
        for j in ARM_JOINTS:
            self.assertAlmostEqual(sol.approach[0][j], NOW[j], places=6)
            self.assertAlmostEqual(sol.ret[-1][j], NOW[j], places=6)
        # Verify closed fingertip (TCP - (tip_below + CLOSED_TIP_EXTENSION_M) * z + arm_z_bias)
        # reaches start and end points along push segment.
        cand = plan.candidates[sol.candidate_index]
        _, start_tip, end_tip = plan.candidate_base_points(cand)
        fk_start = CHAIN.fk(sol.push[0])
        fk_end = CHAIN.fk(sol.push[-1])
        z_bias = np.array([0.0, 0.0, ARM_Z_BIAS])
        got_start = fk_start[:3, 3] - (TIP_BELOW + CLOSED_TIP_EXTENSION_M) * fk_start[:3, 2] + z_bias
        got_end = fk_end[:3, 3] - (TIP_BELOW + CLOSED_TIP_EXTENSION_M) * fk_end[:3, 2] + z_bias
        self.assertLess(float(np.linalg.norm(got_start - start_tip)), 1e-3)
        self.assertLess(float(np.linalg.norm(got_end - end_tip)), 1e-3)
        # Verify time_path produces monotonic rest-to-rest samples with the exact limits tuple.
        limits = (min(CHAIN.velocity(n) for n in ARM_JOINTS),
                  ARM_CFG.max_acceleration, ARM_CFG.max_fingertip_speed)
        for seg in (sol.approach, sol.descend, sol.push, sol.release, sol.ret):
            samples = time_path(CHAIN, ARM_JOINTS, seg, TIP_BELOW, 0.2, 0.2, limits)
            self.assertGreaterEqual(len(samples), 2)
            self.assertEqual(samples[0][0], 0.0)
            self.assertGreater(samples[-1][0], 0.0)

    def test_center_cluster_solves_full_sg2_ik(self):
        cells = [
            make_cell(1, -0.025, -0.019),
            make_cell(2, 0.025, -0.019),
            make_cell(3, -0.025, 0.019),
            make_cell(4, 0.025, 0.019),
        ]
        self._assert_solves(cells, 'center')

    def test_left_top_cluster_solves_full_sg2_ik(self):
        cells = [
            make_cell(1, 0.095, -0.062),
            make_cell(2, 0.045, -0.062),
            make_cell(3, 0.095, -0.024),
            make_cell(4, 0.045, -0.024),
        ]
        self._assert_solves(cells, 'left-top')

    def test_left_bottom_cluster_solves_full_sg2_ik(self):
        cells = [
            make_cell(1, 0.095, 0.062),
            make_cell(2, 0.045, 0.062),
            make_cell(3, 0.095, 0.024),
            make_cell(4, 0.045, 0.024),
        ]
        self._assert_solves(cells, 'left-bottom')

    def test_cluster_plan_kind_and_result_code(self):
        self.assertEqual(plan_kind('cluster: 10 frames: 4 objects, none graspable'), 'cluster')

        class FakeHooks:
            error_code = ''
            message = ''

        hooks = FakeHooks()
        self.assertEqual(pick_result_code('cluster', hooks), 1)
        self.assertEqual(hooks.error_code, 'PICK_CLUSTER_BLOCKED')


if __name__ == '__main__':
    unittest.main()
