"""Offline tests of the shared initial-pose rule; no ROS graph or robot commands."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from initial_pose_check import (  # noqa: E402
    INITIAL_ARM,
    InitialPoseCheck,
    arm_joints,
    view_window_open,
)

NAMES = arm_joints("right") + ["lift_joint"] + arm_joints("left")


def state(right=None, lift=-0.100, left=None):
    return list(right or INITIAL_ARM) + [lift] + list(left or [0.0] * 7)


class InitialPoseCheckTest(unittest.TestCase):
    def feed(self, check, positions, start=0.0, end=1.0, step=0.1):
        t = start
        while t <= end + 1e-9:
            check.observe(t, NAMES, positions)
            t += step
        return t - step

    def test_still_at_initial_pose(self):
        check = InitialPoseCheck("right")
        now = self.feed(check, state())
        self.assertIsNone(check.reason(now))

    def test_other_arm_does_not_matter(self):
        check = InitialPoseCheck("right")
        now = self.feed(check, state(left=[0.5] * 7))
        self.assertIsNone(check.reason(now))

    def test_joint_outside_tolerance(self):
        moved = list(INITIAL_ARM)
        moved[3] += 0.03
        check = InitialPoseCheck("right")
        now = self.feed(check, state(right=moved))
        self.assertTrue(check.reason(now).startswith("NOT_INITIAL_POSE: arm_r_joint4"))

    def test_lift_must_be_at_initial_height(self):
        check = InitialPoseCheck("right")
        now = self.feed(check, state(lift=-0.05))
        self.assertTrue(check.reason(now).startswith("NOT_INITIAL_POSE: lift_joint"))

    def test_arriving_arm_is_not_still(self):
        check = InitialPoseCheck("right")
        moving = list(INITIAL_ARM)
        moving[0] += 0.015  # Inside the pose tolerance but still moving.
        self.feed(check, state(), start=0.0, end=0.5)
        check.observe(0.6, NAMES, state(right=moving))
        now = self.feed(check, state(), start=0.7, end=1.0)
        self.assertEqual(check.reason(now), "MOVING: arm_r_joint1")
        self.assertIsNone(check.reason(self.feed(check, state(), start=1.1, end=1.8)))

    def test_short_history_and_stale_states(self):
        check = InitialPoseCheck("left")
        check.observe(0.0, NAMES, state(left=INITIAL_ARM))
        self.assertEqual(check.reason(0.1), "SETTLING")
        now = self.feed(check, state(left=INITIAL_ARM))
        self.assertIsNone(check.reason(now))
        self.assertEqual(check.reason(now + 1.0), "JOINT_STATES_STALE")
        self.assertEqual(InitialPoseCheck("left").reason(0.0), "NO_JOINT_STATES")

    def test_judged_at_image_stamp(self):
        # The basket observer passes joint header stamps and the image stamp.
        check = InitialPoseCheck("right")
        last = self.feed(check, state(), start=0.0, end=2.0, step=0.01)
        self.assertIsNone(check.reason(last - 0.15))  # Image older than the newest joint state.
        self.assertIsNone(check.reason(last + 0.45))  # Within max_age of the image.
        self.assertEqual(check.reason(last + 0.6), "JOINT_STATES_STALE")  # Real gap.

    def test_moving_seen_at_image_stamp(self):
        check = InitialPoseCheck("right")
        moving = list(INITIAL_ARM)
        moving[1] += 0.01
        self.feed(check, state(), start=0.0, end=1.0, step=0.01)
        check.observe(1.01, NAMES, state(right=moving))
        self.assertEqual(check.reason(0.95), "MOVING: arm_r_joint2")  # Newest state still counts.

    def test_cup_view_window(self):
        self.assertFalse(view_window_open(None, 10.0, 5.0))  # No request: initial pose only.
        self.assertFalse(view_window_open(10.0, 9.99, 5.0))  # Image taken before the request.
        self.assertTrue(view_window_open(10.0, 10.0, 5.0))
        self.assertTrue(view_window_open(10.0, 15.0, 5.0))
        self.assertFalse(view_window_open(10.0, 15.01, 5.0))  # Window over: never stays open.


if __name__ == "__main__":
    unittest.main()
