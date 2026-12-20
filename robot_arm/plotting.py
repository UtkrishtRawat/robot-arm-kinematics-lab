"""Small SVG writers so the demo needs no plotting library."""

import math

from .kinematics import forward_kinematics


def _svg_start(width, height, title):
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" '
        f'height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#fbfbf8"/>',
        f'<text x="24" y="34" font-family="Arial, sans-serif" '
        f'font-size="20" font-weight="bold" fill="#222">{title}</text>',
    ]


def _mapper(width, height, limit=1.18):
    scale = min(width, height - 50) / (2 * limit)
    origin_x = width / 2
    origin_y = height / 2 + 24

    def convert(x, y):
        return origin_x + x * scale, origin_y - y * scale

    return convert, scale


def _axes(lines, convert, limit=1.18):
    x0, y0 = convert(-limit, 0)
    x1, _ = convert(limit, 0)
    _, y_top = convert(0, limit)
    _, y_bottom = convert(0, -limit)
    lines.append(
        f'<line x1="{x0:.1f}" y1="{y0:.1f}" x2="{x1:.1f}" y2="{y0:.1f}" '
        'stroke="#cccccc"/>'
    )
    lines.append(
        f'<line x1="{x0 + (x1 - x0) / 2:.1f}" y1="{y_top:.1f}" '
        f'x2="{x0 + (x1 - x0) / 2:.1f}" y2="{y_bottom:.1f}" '
        'stroke="#cccccc"/>'
    )


def _draw_obstacle(lines, convert, scale, obstacle):
    cx, cy = convert(obstacle.x, obstacle.y)
    radius = obstacle.radius * scale
    lines.append(
        f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{radius:.1f}" '
        'fill="#f2c6c6" stroke="#b44" stroke-width="2"/>'
    )
    lines.append(
        f'<text x="{cx + radius + 5:.1f}" y="{cy:.1f}" '
        'font-family="Arial, sans-serif" font-size="12" fill="#933">'
        f'{obstacle.name}</text>'
    )


def write_arm_pose_svg(path, q_deg, obstacle=None, target=None):
    width, height = 760, 620
    convert, scale = _mapper(width, height)
    lines = _svg_start(width, height, "3-DOF arm pose")
    _axes(lines, convert)
    if obstacle:
        _draw_obstacle(lines, convert, scale, obstacle)

    points, pose = forward_kinematics(q_deg)
    screen_points = [convert(x, y) for x, y in points]
    polyline = " ".join(f"{x:.1f},{y:.1f}" for x, y in screen_points)
    lines.append(
        f'<polyline points="{polyline}" fill="none" stroke="#245a8f" '
        'stroke-width="10" stroke-linecap="round" stroke-linejoin="round"/>'
    )
    for index, (x, y) in enumerate(screen_points):
        lines.append(
            f'<circle cx="{x:.1f}" cy="{y:.1f}" r="8" fill="#fff" '
            'stroke="#245a8f" stroke-width="3"/>'
        )
        label = ["base", "elbow", "wrist", "tip"][index]
        lines.append(
            f'<text x="{x + 11:.1f}" y="{y - 9:.1f}" '
            'font-family="Arial, sans-serif" font-size="12" '
            f'fill="#333">{label}</text>'
        )

    if target:
        tx, ty = convert(target[0], target[1])
        lines.append(
            f'<path d="M {tx - 9:.1f} {ty:.1f} L {tx + 9:.1f} {ty:.1f} '
            f'M {tx:.1f} {ty - 9:.1f} L {tx:.1f} {ty + 9:.1f}" '
            'stroke="#178a4c" stroke-width="3"/>'
        )

    lines.append(
        f'<text x="24" y="{height - 24}" font-family="Arial, sans-serif" '
        f'font-size="13" fill="#444">q = ({q_deg[0]:.1f}, {q_deg[1]:.1f}, '
        f'{q_deg[2]:.1f}) deg   tip = ({pose[0]:.3f}, {pose[1]:.3f}) m   '
        f'phi = {pose[2]:.1f} deg</text>'
    )
    lines.append("</svg>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_workspace_svg(path, targets):
    width, height = 760, 620
    convert, scale = _mapper(width, height)
    lines = _svg_start(width, height, "Sampled workspace")
    _axes(lines, convert)

    # Coarse joint sampling is enough for a picture. It is not a proof
    # that every point between the dots is reachable with a chosen phi.
    lines.append('<g fill="#7aa6c7" opacity="0.45">')
    for q1 in range(-165, 166, 15):
        for q2 in range(-135, 136, 27):
            for q3 in range(-135, 136, 45):
                _, (x, y, _) = forward_kinematics((q1, q2, q3))
                sx, sy = convert(x, y)
                lines.append(f'<circle cx="{sx:.0f}" cy="{sy:.0f}" r="2"/>')
    lines.append("</g>")

    cx, cy = convert(0, 0)
    lines.append(
        f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{1.05 * scale:.1f}" '
        'fill="none" stroke="#999" stroke-dasharray="6 5"/>'
    )
    for label, x, y, ok in targets:
        sx, sy = convert(x, y)
        colour = "#178a4c" if ok else "#b42318"
        lines.append(
            f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="6" fill="{colour}"/>'
        )
        lines.append(
            f'<text x="{sx + 9:.1f}" y="{sy - 7:.1f}" '
            'font-family="Arial, sans-serif" font-size="12" '
            f'fill="{colour}">{label}</text>'
        )

    lines.append(
        f'<text x="24" y="{height - 24}" font-family="Arial, sans-serif" '
        'font-size="13" fill="#444">Dashed circle = total link length '
        '(1.05 m). Dots are sampled tip positions.</text>'
    )
    lines.append("</svg>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_trajectory_svg(path, trajectory, start_deg, end_deg, obstacle=None):
    width, height = 760, 620
    convert, scale = _mapper(width, height)
    lines = _svg_start(width, height, "Tip trajectory")
    _axes(lines, convert)
    if obstacle:
        _draw_obstacle(lines, convert, scale, obstacle)

    # Faint arm outlines every second make it easier to see the motion
    # than the tip path alone.
    for point in trajectory[::20]:
        arm_points, _ = forward_kinematics(point.q_deg)
        screen = [convert(x, y) for x, y in arm_points]
        polyline = " ".join(f"{x:.1f},{y:.1f}" for x, y in screen)
        lines.append(
            f'<polyline points="{polyline}" fill="none" stroke="#b8c9d8" '
            'stroke-width="3" stroke-linecap="round"/>'
        )

    path_points = " ".join(
        f"{convert(point.tip_x, point.tip_y)[0]:.1f},"
        f"{convert(point.tip_x, point.tip_y)[1]:.1f}"
        for point in trajectory
    )
    lines.append(
        f'<polyline points="{path_points}" fill="none" stroke="#d97706" '
        'stroke-width="3"/>'
    )
    for label, q in (("start", start_deg), ("end", end_deg)):
        _, (x, y, _) = forward_kinematics(q)
        sx, sy = convert(x, y)
        lines.append(
            f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="6" fill="#d97706"/>'
        )
        lines.append(
            f'<text x="{sx + 9:.1f}" y="{sy - 7:.1f}" '
            'font-family="Arial, sans-serif" font-size="12" '
            f'fill="#8a4b00">{label}</text>'
        )

    lines.append(
        f'<text x="24" y="{height - 24}" font-family="Arial, sans-serif" '
        'font-size="13" fill="#444">Orange line = end-effector path. '
        'Pale outlines are sampled arm poses.</text>'
    )
    lines.append("</svg>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_pid_svg(path, samples):
    width, height = 820, 560
    left, right, top, bottom = 70, 780, 70, 480
    max_time = samples[-1].time_s
    values = [angle for sample in samples for angle in sample.q_deg]
    values += list(samples[-1].target_deg)
    low = math.floor((min(values) - 10) / 10) * 10
    high = math.ceil((max(values) + 10) / 10) * 10

    def convert(time_s, angle):
        x = left + (time_s / max_time) * (right - left)
        y = bottom - ((angle - low) / (high - low)) * (bottom - top)
        return x, y

    lines = _svg_start(width, height, "PID joint response")
    lines.append(
        f'<line x1="{left}" y1="{bottom}" x2="{right}" y2="{bottom}" '
        'stroke="#888"/>'
    )
    lines.append(
        f'<line x1="{left}" y1="{top}" x2="{left}" y2="{bottom}" '
        'stroke="#888"/>'
    )
    for tick in range(int(low), int(high) + 1, 20):
        _, y = convert(0, tick)
        lines.append(
            f'<line x1="{left}" y1="{y:.1f}" x2="{right}" y2="{y:.1f}" '
            'stroke="#e3e3e3"/>'
        )
        lines.append(
            f'<text x="28" y="{y + 4:.1f}" font-family="Arial, sans-serif" '
            f'font-size="11" fill="#555">{tick}</text>'
        )
    for second in range(int(max_time) + 1):
        x, _ = convert(second, low)
        lines.append(
            f'<text x="{x - 4:.1f}" y="{bottom + 22}" '
            'font-family="Arial, sans-serif" font-size="11" '
            f'fill="#555">{second}</text>'
        )

    colours = ["#245a8f", "#d97706", "#178a4c"]
    target = samples[-1].target_deg
    for joint in range(3):
        _, target_y = convert(0, target[joint])
        lines.append(
            f'<line x1="{left}" y1="{target_y:.1f}" x2="{right}" '
            f'y2="{target_y:.1f}" stroke="{colours[joint]}" '
            'stroke-dasharray="5 5" opacity="0.55"/>'
        )
        points = " ".join(
            f"{convert(sample.time_s, sample.q_deg[joint])[0]:.1f},"
            f"{convert(sample.time_s, sample.q_deg[joint])[1]:.1f}"
            for sample in samples[::4]
        )
        lines.append(
            f'<polyline points="{points}" fill="none" '
            f'stroke="{colours[joint]}" stroke-width="2.5"/>'
        )
        lines.append(
            f'<text x="{600 + joint * 62}" y="34" '
            'font-family="Arial, sans-serif" font-size="13" '
            f'fill="{colours[joint]}">q{joint + 1}</text>'
        )

    lines.append(
        f'<text x="{left}" y="{height - 24}" '
        'font-family="Arial, sans-serif" font-size="13" fill="#444">'
        'Time (s) on x-axis, joint angle (deg) on y-axis. '
        'Dashed lines are targets.</text>'
    )
    lines.append("</svg>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
