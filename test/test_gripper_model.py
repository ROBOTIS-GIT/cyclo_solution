"""Tool-frame/geometry regression checks; no ROS graph or robot commands."""
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory

SOURCE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SOURCE / 'scripts'))
sys.path.insert(0, str(SOURCE / 'modules/dynamixel_pick/ffw_pick'))
from generate_sg2_gripper_model import (
    FINGER_PROFILE, FULLY_OPEN_GAP, LAYER_M, PIN_TO_FACE, PROFILE_END,
    TIP_Z, WIDTH_PROFILE, extended_model, finger_layers,
    finger_thickness, opening_correction)
import yaml
from ffw_pick.kinematics import Chain, link_boxes, tip
from ffw_pick.analytic_ik import ArmIK


class TestExtendedTools(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        base = Path(get_package_share_directory('ffw_description')) / 'urdf/ffw_sg2_rev1_follower/ffw_sg2_follower.urdf'
        cls.original = base.read_text()
        cls.extended = extended_model(cls.original)

    def test_original_frames_are_preserved_and_new_tcp_is_exactly_45mm(self):
        for side in ('l', 'r'):
            old = Chain(self.original, 'base_link', f'end_effector_{side}_link')
            same = Chain(self.extended, 'base_link', f'end_effector_{side}_link')
            new = Chain(self.extended, 'base_link', f'gripper_{side}_tcp')
            values = {f'arm_{side}_joint{i}': q for i, q in enumerate(
                (1.05, 0.2 if side == 'l' else -0.2, 0.1, -2.27, 0.3, 0.35, 0.2), 1)}
            np.testing.assert_allclose(same.fk(values), old.fk(values), atol=1e-12)
            # New TCP + zero calibration equals the old explicit 45 mm tip offset.
            np.testing.assert_allclose(tip(new, values, 0), tip(old, values, .045), atol=1e-12)
            np.testing.assert_allclose(new.fk(values)[:3, :3], old.fk(values)[:3, :3])
            arm = ArmIK(new, [f'arm_{side}_joint{i}' for i in range(1, 8)])
            pose = new.fk(values)
            rows, _ = arm.solve(values, pose[:3, 3], pose[:3, :3], q7=values[f'arm_{side}_joint7'])
            self.assertTrue(len(rows))
            expected = np.array([values[n] for n in arm.names])
            self.assertLess(np.abs(rows - expected).max(axis=1).min(), 1e-6)

    def test_extension_collisions_follow_each_distal_finger(self):
        root = ET.fromstring(self.extended)
        for side in ('l', 'r'):
            for finger in ('r2', 'l2'):
                link = root.find(f"link[@name='gripper_{side}_rh_p12_rn_{finger}']")
                boxes = [part for part in link.findall('collision')
                         if part.get('name', '').startswith('demo_extension_')]
                self.assertEqual(len(boxes), len(finger_layers()))
                ends = []
                for part in boxes:
                    center = float(part.find('origin').get('xyz').split()[2])
                    height = float(part.find('geometry/box').get('size').split()[2])
                    ends.append(center + height / 2)
                self.assertAlmostEqual(max(ends), TIP_Z, places=8)
                self.assertIsNotNone(link.find('collision/geometry/mesh'))

    def test_shared_boxes_include_moving_stls_and_extensions(self):
        for side in ('l', 'r'):
            links = [f'gripper_{side}_rh_p12_rn_{f}' for f in ('r1', 'l1', 'r2', 'l2')]
            ends = []
            for q in (0., .4, .8):
                groups = link_boxes(self.extended, f'arm_{side}_link7', f'gripper_{side}_tcp',
                                    links, {f'gripper_{side}_joint1': q})
                self.assertEqual(sum(len(c) for _, c, _ in groups), 4 + 2 * len(finger_layers()))
                ends.append(min((c[:, 2] - h @ abs(r[2])).min() for r, c, h in groups))
            self.assertTrue(ends[0] > ends[1] > ends[2])

    def test_layers_cover_the_measured_taper_closely(self):
        for height, thickness in FINGER_PROFILE:
            self.assertAlmostEqual(finger_thickness(height), thickness, places=12)
        layers = finger_layers()
        self.assertAlmostEqual(layers[0][0], 0.0)
        self.assertAlmostEqual(layers[-1][1], PROFILE_END)
        for low, high, thickness in layers:
            self.assertLessEqual(high - low, LAYER_M + 1e-12)
            for height in np.linspace(low, high, 11):
                margin = thickness - finger_thickness(height)
                self.assertGreaterEqual(margin, -1e-12)  # never thinner than measured
                self.assertLessEqual(margin, 0.002)  # 2.5 mm layers: at most 1.75 mm thicker

    def test_measured_pin_and_width_profile(self):
        self.assertAlmostEqual(TIP_Z, .085)
        self.assertAlmostEqual(PIN_TO_FACE, .005)
        self.assertEqual(WIDTH_PROFILE, ((0., .010), (.050, .025)))
        root = ET.fromstring(self.extended)
        for side in ('l', 'r'):
            for finger, sign in (('r2', 1), ('l2', -1)):
                link = root.find(f"link[@name='gripper_{side}_rh_p12_rn_{finger}']")
                boxes = [c for c in link.findall('collision') if c.find('geometry/box') is not None]
                for box, (_, high, _) in zip(boxes, finger_layers()):
                    width, thick, _ = map(float, box.find('geometry/box').get('size').split())
                    center = float(box.find('origin').get('xyz').split()[1])
                    self.assertAlmostEqual(width, min(.025, .010 + .3 * high))
                    self.assertAlmostEqual(thick / 2 - sign * center,
                                           .005 + opening_correction(root, side))

    def test_inner_faces_match_the_measured_opening_table(self):
        self.assertAlmostEqual(FULLY_OPEN_GAP, .092)
        path = SOURCE / 'modules/dynamixel_pick/ffw_pick/config/gripper_table.yaml'
        table = yaml.safe_load(path.read_text())['table']
        for side in ('l', 'r'):
            links = [f'gripper_{side}_rh_p12_rn_{f}' for f in ('r2', 'l2')]
            for q, gap in table:
                groups = link_boxes(self.extended, f'arm_{side}_link7', f'gripper_{side}_tcp',
                                    links, {f'gripper_{side}_joint1': q})
                faces = [c[1] - np.sign(c[1]) * (abs(r[1]) @ h)
                         for r, centers, halves in groups for c, h in zip(centers, halves)
                         if h[2] <= LAYER_M / 2 + 1e-9]
                self.assertEqual(len(faces), 2 * len(finger_layers()))
                np.testing.assert_allclose(np.abs(faces), gap / 2, rtol=0,
                                           atol=1e-9 if q == 0 else .001, err_msg=f'{side} q={q}')

    def test_point_cloud_taper_covers_the_profile(self):
        path = SOURCE / 'modules/dynamixel_pick/ffw_grasp/config/dynamixel_top_grasp.yaml'
        task = next(iter(yaml.safe_load(path.read_text()).values()))['ros__parameters']
        # ffw_grasp's linear taper never makes the finger thinner than measured.
        for height, thickness in FINGER_PROFILE:
            line = min(task['finger_tip'] + (task['finger_thick'] - task['finger_tip'])
                       * height / task['taper_height'], task['finger_max'])
            self.assertGreaterEqual(line, thickness - 1e-12)

    def test_cannot_apply_extension_twice(self):
        with self.assertRaisesRegex(ValueError, 'already'):
            extended_model(self.extended)


if __name__ == '__main__':
    unittest.main()
