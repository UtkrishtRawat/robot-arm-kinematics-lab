"""Kinematics for a small planar 3-DOF arm.

Angles at the public boundary are in degrees because that is easier to type
in the demo and compare with a protractor. The solver itself uses radians.
Joint angles are relative to the previous link, not absolute angles.
"""

from dataclasses import dataclass
import math


LINK_LENGTHS = (0.45, 0.35, 0.25)  # metres
JOINT_LIMITS = ((-170.0, 170.0), (-150.0, 150.0), (-150.0, 150.0))


@dataclass
class IKResult:
    success: bool
    q_deg: tuple[float, float, float]
    position_error: float
    angle_error_deg: float | None
    iterations: int
    seed_deg: tuple[float, float, float]
    message: str


def wrap_deg(angle):
    """Put an angle in the -180 to 180 degree range."""
    return (angle + 180.0) % 360.0 - 180.0


def clamp_to_limits(q_deg):
    return tuple(
        max(low, min(high, angle))
        for angle, (low, high) in zip(q_deg, JOINT_LIMITS)
    )


def check_joint_limits(q_deg):
    if len(q_deg) != 3:
        raise ValueError("expected three joint angles")
    for angle, (low, high) in zip(q_deg, JOINT_LIMITS):
        if angle < low or angle > high:
            return False
    return True


def forward_kinematics(q_deg, link_lengths=LINK_LENGTHS):
    """Return joint points and the end-effector pose.

    The returned points are base, elbow, wrist and tip. Pose is
    (x, y, phi_deg), where phi is the direction of the last link.
    """
    if len(q_deg) != 3:
        raise ValueError("expected three joint angles")

    x = 0.0
    y = 0.0
    heading = 0.0
    points = [(0.0, 0.0)]

    for angle_deg, length in zip(q_deg, link_lengths):
        heading += math.radians(angle_deg)
        x += length * math.cos(heading)
        y += length * math.sin(heading)
        points.append((x, y))

    return points, (x, y, wrap_deg(math.degrees(heading)))


def _jacobian(q_rad, link_lengths=LINK_LENGTHS):
    """Jacobian for x, y and heading. q is in radians here."""
    headings = []
    running = 0.0
    for angle in q_rad:
        running += angle
        headings.append(running)

    rows = [[0.0, 0.0, 0.0] for _ in range(3)]
    for joint in range(3):
        dx = 0.0
        dy = 0.0
        for link in range(joint, 3):
            dx -= link_lengths[link] * math.sin(headings[link])
            dy += link_lengths[link] * math.cos(headings[link])
        rows[0][joint] = dx
        rows[1][joint] = dy
        rows[2][joint] = 1.0
    return rows


def _solve_linear(matrix, vector):
    """Tiny Gaussian elimination helper; numpy felt unnecessary for 3x3."""
    size = len(vector)
    rows = [list(matrix[i]) + [vector[i]] for i in range(size)]

    for col in range(size):
        pivot = max(range(col, size), key=lambda r: abs(rows[r][col]))
        if abs(rows[pivot][col]) < 1e-12:
            return None
        rows[col], rows[pivot] = rows[pivot], rows[col]

        divisor = rows[col][col]
        rows[col] = [value / divisor for value in rows[col]]
        for row in range(size):
            if row == col:
                continue
            factor = rows[row][col]
            rows[row] = [
                value - factor * pivot_value
                for value, pivot_value in zip(rows[row], rows[col])
            ]
    return [rows[i][-1] for i in range(size)]


def _ik_from_seed(target_x, target_y, target_phi_deg, seed_deg):
    q = [math.radians(angle) for angle in clamp_to_limits(seed_deg)]
    use_angle = target_phi_deg is not None
    damping = 0.035

    for iteration in range(1, 121):
        q_deg = tuple(math.degrees(angle) for angle in q)
        _, (x, y, phi_deg) = forward_kinematics(q_deg)
        error = [target_x - x, target_y - y]
        if use_angle:
            error.append(math.radians(wrap_deg(target_phi_deg - phi_deg)))

        pos_error = math.hypot(error[0], error[1])
        angle_error = abs(math.degrees(error[2])) if use_angle else None
        if pos_error < 0.0005 and (angle_error is None or angle_error < 0.05):
            return IKResult(
                True,
                tuple(round(angle, 6) for angle in q_deg),
                pos_error,
                angle_error,
                iteration - 1,
                tuple(seed_deg),
                "converged",
            )

        jac = _jacobian(q)
        if not use_angle:
            jac = jac[:2]

        # Damped least squares: (J J^T + lambda^2 I) y = error,
        # then dq = J^T y. Plain Newton steps jumped around near
        # straight-arm poses when I first tried this.
        rows = len(jac)
        normal = [[0.0] * rows for _ in range(rows)]
        for i in range(rows):
            for j in range(rows):
                normal[i][j] = sum(jac[i][k] * jac[j][k] for k in range(3))
            normal[i][i] += damping * damping

        helper = _solve_linear(normal, error)
        if helper is None:
            break

        step = [sum(jac[row][joint] * helper[row] for row in range(rows))
                for joint in range(3)]

        # Cap each update so one bad seed does not throw the arm
        # straight into a joint limit.
        biggest = max(abs(value) for value in step)
        if biggest > 0.35:
            step = [value * 0.35 / biggest for value in step]

        q = [angle + delta for angle, delta in zip(q, step)]
        q_deg = clamp_to_limits(tuple(math.degrees(angle) for angle in q))
        q = [math.radians(angle) for angle in q_deg]

    q_deg = tuple(math.degrees(angle) for angle in q)
    _, (x, y, phi_deg) = forward_kinematics(q_deg)
    pos_error = math.hypot(target_x - x, target_y - y)
    angle_error = (
        abs(wrap_deg(target_phi_deg - phi_deg)) if use_angle else None
    )
    return IKResult(
        False,
        tuple(round(angle, 6) for angle in q_deg),
        pos_error,
        angle_error,
        120,
        tuple(seed_deg),
        "did not converge from this seed",
    )


def default_seeds():
    # A fixed seed set keeps the demo repeatable. Random restarts worked,
    # but then the sample output changed every run.
    return [
        (0.0, 0.0, 0.0),
        (35.0, -55.0, 40.0),
        (35.0, 55.0, -40.0),
        (-35.0, -55.0, 40.0),
        (-35.0, 55.0, -40.0),
        (80.0, -90.0, 45.0),
        (80.0, 70.0, -80.0),
        (-80.0, -70.0, 80.0),
        (-80.0, 90.0, -45.0),
        (130.0, -80.0, 30.0),
        (-130.0, 80.0, -30.0),
        (15.0, 110.0, -110.0),
    ]


def inverse_kinematics(target_x, target_y, target_phi_deg=None, seeds=None,
                       preferred_q_deg=None):
    """Try several seeds and keep the best converged answer.

    If a preferred pose is supplied, solutions needing less joint travel
    from that pose win. This avoids picking the awkward elbow branch just
    because its numerical error is a fraction of a millimetre smaller.
    """
    if seeds is None:
        seeds = default_seeds()

    attempts = [
        _ik_from_seed(target_x, target_y, target_phi_deg, seed)
        for seed in seeds
    ]
    converged = [attempt for attempt in attempts if attempt.success]
    if converged:
        def score(result):
            travel = 0.0
            if preferred_q_deg is not None:
                travel = sum(
                    abs(angle - preferred)
                    for angle, preferred in zip(
                        result.q_deg, preferred_q_deg
                    )
                )
            return travel + 1000.0 * result.position_error

        return min(converged, key=score)

    best = min(attempts, key=lambda result: result.position_error)
    best.message = "no seed converged; target may be unreachable"
    return best


def is_reachable(target_x, target_y, target_phi_deg=None):
    """Quick radius check first, then let IK make the final call."""
    distance = math.hypot(target_x, target_y)
    if distance > sum(LINK_LENGTHS) + 1e-9:
        return False
    return inverse_kinematics(target_x, target_y, target_phi_deg).success
