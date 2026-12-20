import math
import unittest

from robot_arm.kinematics import (
    check_joint_limits,
    forward_kinematics,
    inverse_kinematics,
    is_reachable,
)


class KinematicsTests(unittest.TestCase):
    def test_straight_arm_reaches_total_length(self):
        points, pose = forward_kinematics((0, 0, 0))
        self.assertEqual(len(points), 4)
        self.assertAlmostEqual(pose[0], 1.05)
        self.assertAlmostEqual(pose[1], 0.0)
        self.assertAlmostEqual(pose[2], 0.0)

    def test_right_angle_pose(self):
        _, pose = forward_kinematics((90, 0, 0))
        self.assertAlmostEqual(pose[0], 0.0, places=6)
        self.assertAlmostEqual(pose[1], 1.05)
        self.assertAlmostEqual(pose[2], 90.0)

    def test_relative_joint_angles(self):
        # Headings are 0, 90 and 90 degrees for these relative angles.
        _, pose = forward_kinematics((0, 90, 0))
        self.assertAlmostEqual(pose[0], 0.45)
        self.assertAlmostEqual(pose[1], 0.60)
        self.assertAlmostEqual(pose[2], 90.0)

    def test_joint_limits(self):
        self.assertTrue(check_joint_limits((170, -150, 150)))
        self.assertFalse(check_joint_limits((171, 0, 0)))
        self.assertFalse(check_joint_limits((0, 151, 0)))

    def test_inverse_kinematics_recovers_target_pose(self):
        result = inverse_kinematics(0.72, 0.38, -20)
        self.assertTrue(result.success, result.message)
        self.assertLess(result.position_error, 0.001)
        self.assertLess(result.angle_error_deg, 0.1)
        self.assertTrue(check_joint_limits(result.q_deg))

        _, pose = forward_kinematics(result.q_deg)
        self.assertAlmostEqual(pose[0], 0.72, places=3)
        self.assertAlmostEqual(pose[1], 0.38, places=3)

    def test_inverse_kinematics_position_only(self):
        result = inverse_kinematics(-0.55, 0.42)
        self.assertTrue(result.success, result.message)
        self.assertLess(math.hypot(result.position_error, 0), 0.001)

    def test_unreachable_target_fails(self):
        result = inverse_kinematics(1.25, 0.40, 0)
        self.assertFalse(result.success)
        self.assertFalse(is_reachable(1.25, 0.40, 0))

    def test_reachable_target(self):
        self.assertTrue(is_reachable(0.45, 0.68, 35))


if __name__ == "__main__":
    unittest.main()
