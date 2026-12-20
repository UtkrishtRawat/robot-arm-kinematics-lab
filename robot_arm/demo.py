"""Run the small end-to-end demo.

Example:
    python3 -m robot_arm.demo --output-dir sample_output
"""

import argparse
import csv
import json
from pathlib import Path

from .kinematics import (
    JOINT_LIMITS,
    LINK_LENGTHS,
    forward_kinematics,
    inverse_kinematics,
)
from .pid import pid_metrics, simulate_pid
from .plotting import (
    write_arm_pose_svg,
    write_pid_svg,
    write_trajectory_svg,
    write_workspace_svg,
)
from .trajectory import (
    CircleObstacle,
    generate_trajectory,
    trajectory_collision_count,
)


DEFAULT_TARGETS = [
    ("pick pose", 0.72, 0.38, -20.0),
    ("high pose", 0.45, 0.68, 35.0),
    ("left pose", -0.55, 0.42, 120.0),
    ("too far", 1.25, 0.40, 0.0),
]


def parse_args():
    parser = argparse.ArgumentParser(
        description="Solve a few arm poses and write demo results."
    )
    parser.add_argument(
        "--output-dir",
        default="sample_output",
        help="folder for CSV, JSON and SVG output",
    )
    parser.add_argument(
        "--start",
        nargs=3,
        type=float,
        metavar=("Q1", "Q2", "Q3"),
        default=(35.0, -40.0, 20.0),
        help="starting joint angles in degrees",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=4.0,
        help="trajectory and PID simulation duration in seconds",
    )
    return parser.parse_args()


def solve_targets(start_deg):
    results = []
    for label, x, y, phi in DEFAULT_TARGETS:
        result = inverse_kinematics(
            x, y, phi, preferred_q_deg=start_deg
        )
        _, achieved = forward_kinematics(result.q_deg)
        results.append(
            {
                "label": label,
                "target": {"x_m": x, "y_m": y, "phi_deg": phi},
                "success": result.success,
                "q_deg": list(result.q_deg),
                "achieved_pose": {
                    "x_m": round(achieved[0], 6),
                    "y_m": round(achieved[1], 6),
                    "phi_deg": round(achieved[2], 6),
                },
                "position_error_m": round(result.position_error, 8),
                "angle_error_deg": (
                    round(result.angle_error_deg, 6)
                    if result.angle_error_deg is not None
                    else None
                ),
                "iterations": result.iterations,
                "seed_deg": list(result.seed_deg),
                "message": result.message,
            }
        )
    return results


def write_trajectory_csv(path, trajectory):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            ["time_s", "q1_deg", "q2_deg", "q3_deg",
             "q1dot_deg_s", "q2dot_deg_s", "q3dot_deg_s",
             "tip_x_m", "tip_y_m", "collides"]
        )
        for point in trajectory:
            writer.writerow(
                [
                    f"{point.time_s:.2f}",
                    *[f"{angle:.4f}" for angle in point.q_deg],
                    *[f"{rate:.4f}" for rate in point.qdot_deg_s],
                    f"{point.tip_x:.5f}",
                    f"{point.tip_y:.5f}",
                    str(point.collides).lower(),
                ]
            )


def write_pid_csv(path, samples):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            ["time_s", "q1_deg", "q2_deg", "q3_deg",
             "target1_deg", "target2_deg", "target3_deg",
             "torque1_nm", "torque2_nm", "torque3_nm"]
        )
        for sample in samples:
            writer.writerow(
                [
                    f"{sample.time_s:.2f}",
                    *[f"{angle:.4f}" for angle in sample.q_deg],
                    *[f"{angle:.4f}" for angle in sample.target_deg],
                    *[f"{torque:.4f}" for torque in sample.torque_nm],
                ]
            )


def main():
    args = parse_args()
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    start_deg = tuple(args.start)

    ik_results = solve_targets(start_deg)
    first_success = next(item for item in ik_results if item["success"])
    end_deg = tuple(first_success["q_deg"])

    # One fixed obstacle is enough to test the checker. The demo reports
    # collisions; it does not try to plan around the obstacle.
    obstacle = CircleObstacle(0.58, -0.05, 0.09, "fixture")
    trajectory = generate_trajectory(
        start_deg,
        end_deg,
        duration_s=args.duration,
        dt_s=0.05,
        obstacles=[obstacle],
    )
    pid_samples = simulate_pid(
        start_deg, end_deg, duration_s=args.duration, dt_s=0.01
    )
    metrics = pid_metrics(pid_samples)

    summary = {
        "arm": {
            "link_lengths_m": list(LINK_LENGTHS),
            "joint_limits_deg": [list(limit) for limit in JOINT_LIMITS],
            "start_q_deg": list(start_deg),
        },
        "inverse_kinematics": ik_results,
        "trajectory": {
            "duration_s": args.duration,
            "samples": len(trajectory),
            "end_q_deg": list(end_deg),
            "obstacle": {
                "name": obstacle.name,
                "x_m": obstacle.x,
                "y_m": obstacle.y,
                "radius_m": obstacle.radius,
            },
            "collision_samples": trajectory_collision_count(trajectory),
        },
        "pid": metrics,
        "note": "Simulation only; no hardware validation was performed.",
    }

    (output_dir / "results.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    write_trajectory_csv(output_dir / "trajectory.csv", trajectory)
    write_pid_csv(output_dir / "pid_response.csv", pid_samples)
    write_arm_pose_svg(
        output_dir / "arm_pose.svg",
        end_deg,
        obstacle=obstacle,
        target=(first_success["target"]["x_m"],
                first_success["target"]["y_m"]),
    )
    write_workspace_svg(
        output_dir / "workspace.svg",
        [
            (item["label"], item["target"]["x_m"],
             item["target"]["y_m"], item["success"])
            for item in ik_results
        ],
    )
    write_trajectory_svg(
        output_dir / "trajectory.svg",
        trajectory,
        start_deg,
        end_deg,
        obstacle=obstacle,
    )
    write_pid_svg(output_dir / "pid_response.svg", pid_samples)

    print("Inverse kinematics")
    for item in ik_results:
        status = "ok" if item["success"] else "failed"
        print(
            f"  {item['label']}: {status}, q={item['q_deg']}, "
            f"position error={item['position_error_m']:.6f} m"
        )
    print(
        f"Trajectory: {len(trajectory)} samples, "
        f"{summary['trajectory']['collision_samples']} collision samples"
    )
    print(
        "PID final error (deg): "
        f"{metrics['final_error_deg']}, settling time: "
        f"{metrics['settling_time_s']} s"
    )
    print(f"Wrote demo output to {output_dir}")


if __name__ == "__main__":
    main()
