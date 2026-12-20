import unittest

from robot_arm.kinematics import forward_kinematics
from robot_arm.trajectory import (
    CircleObstacle,
    arm_collides,
    generate_trajectory,
    trajectory_collision_count,
)


class TrajectoryTests(unittest.TestCase):
    def test_trajectory_starts_and_ends_at_requested_poses(self):
        trajectory = generate_trajectory(
            (10, -20, 30), (50, 10, -15), duration_s=2.0, dt_s=0.1
        )
        self.assertEqual(len(trajectory), 21)
        self.assertEqual(trajectory[0].q_deg, (10, -20, 30))
        self.assertEqual(trajectory[-1].q_deg, (50, 10, -15))

    def test_endpoint_velocities_are_zero(self):
        trajectory = generate_trajectory(
            (0, 0, 0), (60, -40, 20), duration_s=3.0, dt_s=0.05
        )
        for rate in trajectory[0].qdot_deg_s:
            self.assertAlmostEqual(rate, 0.0)
        for rate in trajectory[-1].qdot_deg_s:
            self.assertAlmostEqual(rate, 0.0)

    def test_collision_checker_finds_link_through_circle(self):
        points, _ = forward_kinematics((0, 0, 0))
        obstacle = CircleObstacle(0.45, 0.0, 0.08)
        self.assertTrue(arm_collides(points, [obstacle]))

    def test_collision_checker_allows_clear_pose(self):
        points, _ = forward_kinematics((90, 0, 0))
        obstacle = CircleObstacle(0.45, 0.0, 0.08)
        self.assertFalse(arm_collides(points, [obstacle]))

    def test_trajectory_reports_collision_samples(self):
        obstacle = CircleObstacle(0.45, 0.0, 0.10)
        trajectory = generate_trajectory(
            (0, 0, 0),
            (5, 0, 0),
            duration_s=1.0,
            dt_s=0.1,
            obstacles=[obstacle],
        )
        self.assertGreater(trajectory_collision_count(trajectory), 0)


if __name__ == "__main__":
    unittest.main()
