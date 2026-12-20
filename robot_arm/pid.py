"""Independent-joint PID simulation.

This is deliberately simple: each joint is a damped second-order system
with a small gravity disturbance and a torque limit. Real arm joints are
coupled, so the numbers here are for comparing gains, not predicting a
physical robot.
"""

from dataclasses import dataclass
import math


@dataclass
class PIDSample:
    time_s: float
    q_deg: tuple[float, float, float]
    qdot_deg_s: tuple[float, float, float]
    target_deg: tuple[float, float, float]
    torque_nm: tuple[float, float, float]


# Rough values for a tabletop arm. They were tuned by watching the step
# response, not identified from hardware.
INERTIA = (1.20, 0.80, 0.45)
DAMPING = (0.35, 0.25, 0.15)
GRAVITY_TORQUE = (1.80, 1.10, 0.50)
KP = (28.0, 22.0, 16.0)
KI = (6.0, 4.5, 3.0)
KD = (6.0, 4.5, 3.0)
TORQUE_LIMIT = (35.0, 25.0, 15.0)


def simulate_pid(start_deg, target_deg, duration_s=4.0, dt_s=0.01):
    if duration_s <= 0 or dt_s <= 0:
        raise ValueError("duration and dt must be positive")

    q = [math.radians(angle) for angle in start_deg]
    qdot = [0.0, 0.0, 0.0]
    integral = [0.0, 0.0, 0.0]
    target = [math.radians(angle) for angle in target_deg]
    samples = []
    steps = round(duration_s / dt_s)

    for index in range(steps + 1):
        time_s = index * dt_s
        headings = []
        running = 0.0
        for angle in q:
            running += angle
            headings.append(running)

        torque = []
        for joint in range(3):
            error = target[joint] - q[joint]
            integral[joint] += error * dt_s
            # Basic anti-windup. Without this the elbow kept overshooting
            # after the torque limit released.
            integral[joint] = max(-1.5, min(1.5, integral[joint]))

            raw = (
                KP[joint] * error
                + KI[joint] * integral[joint]
                - KD[joint] * qdot[joint]
            )
            limit = TORQUE_LIMIT[joint]
            torque.append(max(-limit, min(limit, raw)))

        samples.append(
            PIDSample(
                round(time_s, 6),
                tuple(math.degrees(angle) for angle in q),
                tuple(math.degrees(rate) for rate in qdot),
                tuple(target_deg),
                tuple(torque),
            )
        )

        if index == steps:
            break

        for joint in range(3):
            gravity = GRAVITY_TORQUE[joint] * math.cos(headings[joint])
            acceleration = (
                torque[joint] - DAMPING[joint] * qdot[joint] - gravity
            ) / INERTIA[joint]
            qdot[joint] += acceleration * dt_s
            q[joint] += qdot[joint] * dt_s

    return samples


def pid_metrics(samples, settle_band_deg=2.0):
    if not samples:
        raise ValueError("no PID samples")

    target = samples[-1].target_deg
    final = samples[-1].q_deg
    final_error = [abs(target[i] - final[i]) for i in range(3)]

    settling_time = None
    for sample in samples:
        if all(
            abs(sample.q_deg[i] - target[i]) <= settle_band_deg
            for i in range(3)
        ):
            # Only count it if it stays inside the band afterwards.
            later = samples[samples.index(sample):]
            if all(
                abs(point.q_deg[i] - target[i]) <= settle_band_deg
                for point in later
                for i in range(3)
            ):
                settling_time = sample.time_s
                break

    overshoot = []
    start = samples[0].q_deg
    for joint in range(3):
        direction = 1 if target[joint] >= start[joint] else -1
        furthest = max(
            direction * (sample.q_deg[joint] - target[joint])
            for sample in samples
        )
        overshoot.append(max(0.0, furthest))

    return {
        "final_q_deg": [round(angle, 3) for angle in final],
        "final_error_deg": [round(error, 3) for error in final_error],
        "settling_time_s": settling_time,
        "overshoot_deg": [round(value, 3) for value in overshoot],
        "max_abs_torque_nm": [
            round(max(abs(sample.torque_nm[joint]) for sample in samples), 3)
            for joint in range(3)
        ],
    }
