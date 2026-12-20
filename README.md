# Robot Arm Kinematics Lab

A small simulation project for a planar 3-DOF robot arm. I built it to connect the kinematics equations from class with things that are easier to understand visually: inverse kinematics branches, workspace limits, joint-space trajectories, obstacle checking, and PID response.

The arm has link lengths of 0.45 m, 0.35 m, and 0.25 m. Everything is simulation only. I have not tested this on a physical arm, and the PID model is much simpler than real joint dynamics.

## What it does

- Forward kinematics for relative joint angles
- Numerical inverse kinematics using damped least squares
- Multiple IK seeds, with preference for the solution requiring less joint travel from a starting pose
- Reachability checks with joint limits
- Minimum-jerk joint-space trajectory generation
- Collision checking between arm links and circular obstacles
- Independent-joint PID simulation with torque limits, gravity disturbance, and basic anti-windup
- CSV and JSON result files
- SVG plots generated without any plotting library

Only the Python standard library is used.

## Run it

Python 3.10 or newer is enough.

```bash
python3 -m unittest discover -s tests -v
python3 -m robot_arm.demo --output-dir sample_output
```

The demo solves four target poses. Three are reachable and one is deliberately outside the workspace. It then builds a trajectory to the first target, checks that trajectory against a circular fixture obstacle, and simulates the PID response.

You can also change the starting pose and duration:

```bash
python3 -m robot_arm.demo \
  --start 35 -40 20 \
  --duration 4 \
  --output-dir sample_output
```

## Sample result

From the included run in [`sample_output/results.json`](sample_output/results.json):

| Target | Result | Joint angles (deg) | Position error |
| --- | --- | --- | ---: |
| Pick pose: (0.72, 0.38, -20°) | Solved | 72.27, -66.23, -26.04 | 0.000026 m |
| High pose: (0.45, 0.68, 35°) | Solved | 101.72, -85.81, 19.09 | 0.000045 m |
| Left pose: (-0.55, 0.42, 120°) | Solved | -160.99, -109.10, 30.10 | 0.000127 m |
| Too far: (1.25, 0.40, 0°) | Not reachable | — | 0.275409 m |

The trajectory contains 81 samples over 4 seconds and has no collision samples for the fixture obstacle at (0.58, -0.05) m with radius 0.09 m.

The PID simulation settles inside a 2° band at 3.69 s. Final joint errors are 0.368°, 1.870°, and 1.669°. There is still noticeable overshoot, especially at the wrist, so I would not call the gains finished.

Generated plots:

- [Arm pose](sample_output/arm_pose.svg)
- [Sampled workspace](sample_output/workspace.svg)
- [Tip trajectory](sample_output/trajectory.svg)
- [PID response](sample_output/pid_response.svg)

## Theory used

Joint angles are relative to the previous link. If the cumulative heading of link `i` is:

```text
theta_i = q1 + q2 + ... + qi
```

then forward kinematics is:

```text
x = L1 cos(theta1) + L2 cos(theta2) + L3 cos(theta3)
y = L1 sin(theta1) + L2 sin(theta2) + L3 sin(theta3)
phi = theta3
```

For inverse kinematics, the solver repeatedly applies a damped least-squares update:

```text
dq = J^T (J J^T + lambda^2 I)^-1 e
```

where `J` is the Jacobian and `e` is the position/orientation error. Damping matters near straight-arm configurations, where a plain Newton step can become very large. Several fixed seeds are tried because the same target can have different elbow configurations.

The trajectory uses a quintic minimum-jerk blend:

```text
s(u) = 10u^3 - 15u^4 + 6u^5,   0 <= u <= 1
q(u) = q_start + s(u) (q_end - q_start)
```

This gives zero joint velocity at both ends, although the tip does not follow a straight Cartesian line.

The PID controller is the usual form:

```text
tau = Kp e + Ki integral(e) - Kd qdot
```

Derivative action is applied to measured joint velocity rather than error. Each joint is simulated as a damped second-order system with a simplified gravity torque and a torque limit.

## Project structure

```text
robot-arm-kinematics-lab/
├── robot_arm/
│   ├── kinematics.py   # FK, Jacobian, IK, reachability
│   ├── trajectory.py   # minimum-jerk paths and collision checks
│   ├── pid.py          # joint PID simulation and metrics
│   ├── plotting.py     # hand-written SVG plots
│   └── demo.py         # command-line demo
├── tests/
├── docs/
│   └── project_notes.md
└── sample_output/
```

## Limitations

- The arm is planar. There is no base rotation, wrist roll, or 3D motion.
- IK is numerical, so failure means “no seed converged”, not a mathematical proof for every edge case.
- Collision checking treats links as line segments and obstacles as circles. It does not check self-collision or swept volume between samples.
- The trajectory checker reports collisions but does not plan a path around an obstacle.
- PID joints are independent. Inertia coupling, backlash, encoder noise, motor dynamics, and flexible links are not modelled.
- PID gains and plant parameters were chosen for a tabletop-scale simulation, not identified from hardware.
- Workspace dots are sampled tip positions, not an exact workspace boundary.

## Possible next steps

- Add a simple via-point or RRT planner when the direct trajectory collides
- Compare numerical IK with the analytical solution for this arm
- Add Cartesian-space trajectory generation
- Model coupled joint dynamics and gravity more carefully
- Connect the same interface to a servo-driven desktop arm and compare commanded versus measured angles

## License

MIT. See [LICENSE](LICENSE).
