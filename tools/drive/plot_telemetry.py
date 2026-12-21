"""Dependency-free SVG plots for one completed keyboard-drive telemetry CSV."""
import csv
from html import escape
from pathlib import Path


WIDTH, HEIGHT = 1400, 900
COLORS = {
    "truth": "#20252b",
    "local": "#1687d9",
    "global": "#e4572e",
    "local_opt": "#28a36a",
}
LABELS = {
    "local": "ESKF / local odometry",
    "global": "Global optimization",
    "local_opt": "Local GTSAM optimization",
}


def _text(x, y, value, size=14, anchor="middle", color="#20252b", weight="normal"):
    return (f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" '
            f'font-family="sans-serif" font-size="{size}" font-weight="{weight}" '
            f'fill="{color}">{escape(str(value))}</text>')


def _panel(title, box, rows, time_key, value_key, ylabel, symmetric=False):
    x, y, width, height = box
    left, right, top, bottom = x + 66, x + width - 20, y + 40, y + height - 48
    plot_width, plot_height = right - left, bottom - top
    ts = [float(row[time_key]) for series in rows.values() for row in series]
    values = [float(row[value_key]) for series in rows.values() for row in series]
    t_min, t_max = min(ts), max(ts)
    if t_max <= t_min:
        t_max = t_min + 1.
    value_min, value_max = min(values), max(values)
    if symmetric:
        limit = max(abs(value_min), abs(value_max), 1e-6) * 1.12
        value_min, value_max = -limit, limit
    else:
        margin = max((value_max - value_min) * .08, 1e-6)
        value_min, value_max = value_min - margin, value_max + margin
    result = [_text(x + width / 2, y + 22, title, 17, weight="bold")]
    for tick in range(5):
        fraction = tick / 4
        gx, gy = left + fraction * plot_width, top + fraction * plot_height
        t_value = t_min + fraction * (t_max - t_min)
        v_value = value_max - fraction * (value_max - value_min)
        result.append(f'<path d="M {gx:.1f} {top:.1f} V {bottom:.1f}" '
                      'stroke="#e1e5e8" stroke-width="1"/>')
        result.append(f'<path d="M {left:.1f} {gy:.1f} H {right:.1f}" '
                      'stroke="#e1e5e8" stroke-width="1"/>')
        result.append(_text(gx, bottom + 20, f"{t_value:.1f}", 11))
        result.append(_text(left - 9, gy + 4, f"{v_value:.3g}", 11, anchor="end"))
    result.append(f'<path d="M {left} {top} V {bottom} H {right}" fill="none" '
                  'stroke="#59636e" stroke-width="1.2"/>')
    for source, series in rows.items():
        points = []
        for row in series:
            px = left + (float(row[time_key]) - t_min) / (t_max - t_min) * plot_width
            py = bottom - (float(row[value_key]) - value_min) / (value_max - value_min) * plot_height
            points.append(f"{px:.1f},{py:.1f}")
        result.append(f'<polyline points="{" ".join(points)}" fill="none" '
                      f'stroke="{COLORS[source]}" stroke-width="1.8" '
                      'stroke-linejoin="round" stroke-linecap="round"/>')
    result.append(_text((left + right) / 2, y + height - 7, "Time (s)", 12))
    result.append(f'<text x="{x + 15}" y="{(top + bottom) / 2:.1f}" '
                  f'transform="rotate(-90 {x + 15} {(top + bottom) / 2:.1f})" '
                  'text-anchor="middle" font-family="sans-serif" font-size="12" '
                  f'fill="#20252b">{escape(ylabel)}</text>')
    return result


def _trajectory(box, truth, rows):
    x, y, width, height = box
    left, right, top, bottom = x + 50, x + width - 20, y + 40, y + height - 50
    all_x = [float(r["truth_x"]) for r in truth]
    all_x.extend(float(r["field_x"]) for series in rows.values() for r in series)
    all_y = [float(r["truth_y"]) for r in truth]
    all_y.extend(float(r["field_y"]) for series in rows.values() for r in series)
    x_min, x_max, y_min, y_max = min(all_x), max(all_x), min(all_y), max(all_y)
    span = max(x_max - x_min, y_max - y_min, 1.)
    padding = span * .06
    x_min, x_max = x_min - padding, x_max + padding
    y_min, y_max = y_min - padding, y_max + padding
    scale = min((right - left) / (x_max - x_min), (bottom - top) / (y_max - y_min))
    draw_width, draw_height = scale * (x_max - x_min), scale * (y_max - y_min)
    origin_x = left + (right - left - draw_width) / 2
    origin_y = top + (bottom - top - draw_height) / 2

    def coordinates(series):
        points = []
        for row in series:
            px = origin_x + (float(row["field_x"]) - x_min) * scale
            py = origin_y + draw_height - (float(row["field_y"]) - y_min) * scale
            points.append(f"{px:.1f},{py:.1f}")
        return " ".join(points)

    result = [_text(x + width / 2, y + 22, "Top-down trajectory", 17, weight="bold")]
    result.append(f'<rect x="{origin_x:.1f}" y="{origin_y:.1f}" width="{draw_width:.1f}" '
                  f'height="{draw_height:.1f}" fill="#ffffff" stroke="#59636e"/>')
    truth_points = []
    for row in truth:
        px = origin_x + (float(row["truth_x"]) - x_min) * scale
        py = origin_y + draw_height - (float(row["truth_y"]) - y_min) * scale
        truth_points.append(f"{px:.1f},{py:.1f}")
    result.append(f'<polyline points="{" ".join(truth_points)}" fill="none" '
                  f'stroke="{COLORS["truth"]}" stroke-width="2.6" '
                  'stroke-linejoin="round" stroke-linecap="round"/>')
    for source, series in rows.items():
        result.append(f'<polyline points="{coordinates(series)}" fill="none" '
                      f'stroke="{COLORS[source]}" stroke-width="1.7" '
                      'stroke-linejoin="round" stroke-linecap="round"/>')
    result.append(_text((left + right) / 2, y + height - 7, "X (m)", 12))
    result.append(f'<text x="{x + 15}" y="{(top + bottom) / 2:.1f}" '
                  f'transform="rotate(-90 {x + 15} {(top + bottom) / 2:.1f})" '
                  'text-anchor="middle" font-family="sans-serif" font-size="12" '
                  f'fill="#20252b">Y (m)</text>')
    legend = [("truth", "Ground truth")] + [(s, LABELS[s]) for s in rows]
    for index, (source, label) in enumerate(legend):
        lx, ly = left + 12, origin_y + 20 + index * 23
        result.append(f'<path d="M {lx} {ly} h 22" stroke="{COLORS[source]}" '
                      f'stroke-width="3"/>')
        result.append(_text(lx + 30, ly + 5, label, 12, anchor="start"))
    return result


def plot_telemetry(path):
    """Write and return an SVG comparing all available estimates with truth."""
    path = Path(path)
    if not path.is_file():
        return None
    with path.open(newline="") as stream:
        data = list(csv.DictReader(stream))
    truth = [row for row in data if row.get("source") == "local"]
    rows = {
        source: sorted((row for row in data if row.get("source") == source),
                       key=lambda row: float(row["t_s"]))
        for source in LABELS
    }
    rows = {source: series for source, series in rows.items() if series}
    if not truth or not rows:
        return None

    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{HEIGHT}" '
        f'viewBox="0 0 {WIDTH} {HEIGHT}">',
        '<rect width="100%" height="100%" fill="#fbfcfd"/>',
        _text(WIDTH / 2, 34, f"{path.stem}  |  Trajectory and localization errors",
              21, weight="bold"),
    ]
    svg.extend(_trajectory((20, 55, 650, 800), truth, rows))
    svg.extend(_panel("XY position error (m)", (690, 55, 690, 250), rows,
                      "t_s", "xy_m", "XY error (m)"))
    svg.extend(_panel("Yaw error (deg)", (690, 350, 690, 250), rows,
                      "t_s", "yaw_deg", "Yaw error (deg)", symmetric=True))
    svg.extend(_panel("Height error (m)", (690, 645, 690, 250), rows,
                      "t_s", "z_error_m", "Z error (m)", symmetric=True))
    svg.append("</svg>")
    output = path.with_suffix(".svg")
    output.write_text("\n".join(svg), encoding="utf-8")
    return output
