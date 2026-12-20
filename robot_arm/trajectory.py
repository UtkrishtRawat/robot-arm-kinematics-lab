"""Joint-space trajectories and a very small collision checker."""

from dataclasses import dataclass
import math

from .kinematics import forward_kinematics


@dataclass
class CircleObstacle:
    x: float
    y: float
    radius: float
    name: str = "obstacle"


@dataclass
class TrajectoryPoint:
    time_s: float
    q_deg: tuple[float, float, float]
    qdot_deg_s: tuple[float, float, float]
    tip_x: float
    tip_y: float
    collides: bool = False


def _minimum_jerk(u):
    """Quintic blend with zero velocity and acceleration at both ends."""
    blend = 10 * u**3 - 15 * u**4 + 6 * u**5
    derivative = 30 * u**2 - 60 * u**3 + 30 * u**4
    return blend, derivative


def generate_trajectory(start_deg, end_deg, duration_s=4.0, dt_s=0.05,
                        obstacles=None):
    if duration_s <= 0:
        raise ValueError("duration must be positive")
    if dt_s <= 0:
        raise ValueError("dt must be positive")

    obstacles = obstacles or []
    steps = max(1, round(duration_s / dt_s))
    points = []

    for index in range(steps + 1):
        time_s = min(duration_s, index * dt_s)
        u = time_s / duration_s
        blend, derivative = _minimum_jerk(u)

        q = tuple(
            start + blend * (end - start)
            for start, end in zip(start_deg, end_deg)
        )
        qdot = tuple(
            derivative * (end - start) / duration_s
            for start, end in zip(start_deg, end_deg)
        )
        arm_points, (tip_x, tip_y, _) = forward_kinematics(q)
        points.append(
            TrajectoryPoint(
                round(time_s, 6),
                q,
                qdot,
                tip_x,
                tip_y,
                arm_collides(arm_points, obstacles),
            )
        )
    return points


def _distance_point_to_segment(point, start, end):
    px, py = point
    ax, ay = start
    bx, by = end
    dx = bx - ax
    dy = by - ay
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return math.hypot(px - ax, py - ay)

    t = ((px - ax) * dx + (py - ay) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    closest = (ax + t * dx, ay + t * dy)
    return math.hypot(px - closest[0], py - closest[1])


def arm_collides(arm_points, obstacles, clearance_m=0.015):
    """Check each link as a line segment against circular obstacles.

    Clearance is a rough allowance for link thickness. It is not a
    proper swept-volume or self-collision check.
    """
    for obstacle in obstacles:
        centre = (obstacle.x, obstacle.y)
        for start, end in zip(arm_points, arm_points[1:]):
            distance = _distance_point_to_segment(centre, start, end)
            if distance < obstacle.radius + clearance_m:
                return True
    return False


def trajectory_collision_count(trajectory):
    return sum(1 for point in trajectory if point.collides)
