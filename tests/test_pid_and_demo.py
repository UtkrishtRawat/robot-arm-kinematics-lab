import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from robot_arm.pid import pid_metrics, simulate_pid


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class PIDTests(unittest.TestCase):
    def test_pid_response_settles_near_target(self):
        samples = simulate_pid(
            (15, -35, 55), (35, -20, 25), duration_s=4.0, dt_s=0.01
        )
        metrics = pid_metrics(samples)
        self.assertEqual(len(samples), 401)
        self.assertIsNotNone(metrics["settling_time_s"])
        for error in metrics["final_error_deg"]:
            self.assertLess(error, 2.0)

    def test_torque_stays_inside_limits(self):
        samples = simulate_pid(
            (-80, 70, -60), (80, -70, 60), duration_s=2.0, dt_s=0.01
        )
        limits = (35.0, 25.0, 15.0)
        for sample in samples:
            for torque, limit in zip(sample.torque_nm, limits):
                self.assertLessEqual(abs(torque), limit + 1e-9)


class DemoTests(unittest.TestCase):
    def test_demo_writes_expected_files(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            completed = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "robot_arm.demo",
                    "--output-dir",
                    temp_dir,
                ],
                cwd=PROJECT_ROOT,
                text=True,
                capture_output=True,
                check=False,
            )
            self.assertEqual(completed.returncode, 0, completed.stderr)

            expected = {
                "results.json",
                "trajectory.csv",
                "pid_response.csv",
                "arm_pose.svg",
                "workspace.svg",
                "trajectory.svg",
                "pid_response.svg",
            }
            self.assertTrue(expected.issubset(
                {path.name for path in Path(temp_dir).iterdir()}
            ))

            summary = json.loads(
                (Path(temp_dir) / "results.json").read_text(encoding="utf-8")
            )
            self.assertEqual(len(summary["inverse_kinematics"]), 4)
            self.assertTrue(summary["inverse_kinematics"][0]["success"])
            self.assertFalse(summary["inverse_kinematics"][-1]["success"])


if __name__ == "__main__":
    unittest.main()
