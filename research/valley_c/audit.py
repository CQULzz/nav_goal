#!/usr/bin/env python3
"""Independent 2-D geometry check of the recorded AEDE center poses.

The four separating axes give an exact rectangle/box contact test at each
checked pose. A positive projection gap is a lower bound on Euclidean
clearance. For the interpolated path we additionally subtract half the
largest bound on point motion between consecutive checked poses. This
certifies only linear center interpolation with shortest-angle yaw, not
unobserved dynamics, sensor coverage, or clearance from unmodeled objects.
"""

import argparse
from collections import Counter
import csv
import gzip
import json
import math
from pathlib import Path

import numpy as np
import world

HALF_LENGTH, HALF_WIDTH = 1.0, 0.6
RADIUS = math.hypot(HALF_LENGTH, HALF_WIDTH)
POINT_STEP = 0.01
EPS = 1e-12


def _delta(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _centers(boxes):
    result = []
    for x0, y0, x1, y1 in boxes:
        if not (all(map(math.isfinite, (x0, y0, x1, y1))) and x1 > x0 and y1 > y0):
            raise ValueError("invalid wall box")
        result.append(((x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2))
    if not result:
        raise ValueError("the experiment has no wall boxes")
    return result


def _gap(x, y, yaw, walls):
    """Minimum over boxes of the largest signed separating-axis gap."""
    c, s = math.cos(yaw), math.sin(yaw)
    abs_c, abs_s = abs(c), abs(s)
    extent_x = abs_c * HALF_LENGTH + abs_s * HALF_WIDTH
    extent_y = abs_s * HALF_LENGTH + abs_c * HALF_WIDTH
    best = math.inf
    for wx, wy, hx, hy in walls:
        dx, dy = wx - x, wy - y
        gap = max(abs(dx) - extent_x - hx,
                  abs(dy) - extent_y - hy,
                  abs(c * dx + s * dy) - HALF_LENGTH - abs_c * hx - abs_s * hy,
                  abs(c * dy - s * dx) - HALF_WIDTH - abs_s * hx - abs_c * hy)
        best = min(best, gap)
    return best


def open_csv(path):
    """Fresh simulation logs are plain CSV. Archived odometry is lossless gzip."""
    if path.exists():
        return path.open(encoding="utf-8-sig", newline="")
    return gzip.open(str(path) + ".gz", "rt", encoding="utf-8-sig", newline="")


def _rows(path, fields):
    with open_csv(path) as f:
        rows = csv.DictReader(f)
        if not set(fields) <= set(rows.fieldnames or []):
            raise ValueError(f"missing columns in {path}")
        for row in rows:
            try:
                data = tuple(float(row[key]) for key in fields)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"invalid data in {path} line {rows.line_num}") from exc
            if not all(map(math.isfinite, data)):
                raise ValueError(f"non-finite data in {path} line {rows.line_num}")
            yield data, row


def _scan_check(path, steps, boxes):
    """Offline only: independently predict cardinal returns from logged laser poses."""
    with np.load(path/'scans.npz') as scans:
        if scans['ranges'].shape != (len(steps), 1441):
            raise ValueError('missing or malformed ray scans')
        field = float(scans['range_max'])
        if (abs(field - 5.3) > 1e-5 or abs(float(scans['angle_min']) + math.pi) > 1e-5
                or abs(1440*float(scans['angle_increment']) - 2*math.pi) > 1e-5):
            raise ValueError('incorrect scanner settings')
        largest = 0.
        for step, ray in zip(steps, scans['ranges']):
            x, y = float(step['lidar_x']), float(step['lidar_y'])
            for k, axis in enumerate(((-1,0), (0,-1), (1,0), (0,1))):
                beam = float(ray[360*k])
                if math.isnan(beam) or beam < 0:
                    raise ValueError('unexpected missing or negative range')
                dx, dy = axis
                distances = [field]
                for x0,y0,x1,y1 in boxes:
                    if dx and y0 <= y <= y1:
                        distances += [m for m in (dx*(x0-x), dx*(x1-x)) if m >= 0]
                    if dy and x0 <= x <= x1:
                        distances += [m for m in (dy*(y0-y), dy*(y1-y)) if m >= 0]
                largest = max(largest, abs(min(field, beam) - min(distances)))
        if largest > .02:
            raise ValueError(f'scan / world disagreement at a cardinal beam: {largest} m')
        return largest


def audit(path, no_bay=False):
    """Read physical samples in file order. Route targets never replace odometry."""
    path = Path(path)
    boxes = world.check_geometry(path/'test.world', no_bay)
    walls = _centers(boxes)
    track = [data for data, _ in _rows(path / "track.csv", ("t", "x", "y", "yaw", "v", "w"))]
    if not track:
        raise ValueError("empty track.csv")
    counts = Counter()
    reason = None
    steps = []
    sample = 0
    fields = ("step", "t", "x", "y", "yaw", "gz_x", "gz_y", "gz_yaw",
              "lidar_x", "lidar_y", "lidar_yaw", "target_x", "target_y", "target_yaw")
    for d, row in _rows(path / "steps.csv", fields):
        if d[0] != len(steps) or counts['stop']:
            raise ValueError('missing or out-of-order action')
        # The CSV rounds the relative odometry clock to 0.1 microseconds.
        while sample < len(track) and track[sample][0] < d[1] - 1e-6:
            sample += 1
        if (sample == len(track) or abs(track[sample][0] - d[1]) > 1e-6
                or math.dist(track[sample][1:3], d[2:4]) > 1e-6
                or abs(_delta(track[sample][3] - d[4])) > 1e-6
                or any(abs(v) > 1e-6 for v in track[sample][4:6])):
            raise ValueError('decision does not match a stationary odometry sample')
        if (math.dist(d[2:4],d[5:7]) > .01 or math.dist(d[2:4],d[8:10]) > .01
                or abs(_delta(d[4]-d[7])) > .002 or abs(_delta(d[10])) > .002):
            raise ValueError('Gazebo / odometry disagreement')
        if steps:
            last = steps[-1]
            if (d[1] <= float(last['t']) or
                    math.dist(d[2:4], (float(last['target_x']), float(last['target_y']))) > .025
                    or abs(_delta(d[4] - float(last['target_yaw']))) > .004):
                raise ValueError('trajectory disagrees with previous local goal')
        steps.append(row)
        action = row["action"]
        if action not in {"forward", "reverse", "pivot", "stop"}:
            raise ValueError(f"unknown action {action!r}")
        counts[action] += 1
        reason = row["reason"]
    if counts["stop"] != 1 or not reason:
        raise ValueError("expected one final stopping decision")
    if (abs(track[-1][4]) > 1e-6 or abs(track[-1][5]) > 1e-6
            or abs(track[-1][0] - float(steps[-1]['t'])) > 1e-5):
        raise ValueError("endpoint is not at rest or track ends at wrong time")
    scan_error = _scan_check(path, steps, boxes)

    first_t, x0, y0, yaw0, _, _ = track[0]
    closest_t = first_t
    min_gap = _gap(x0, y0, yaw0, walls)
    contacts = observed_contacts = int(min_gap <= EPS)
    checked = 1
    forward = reverse = 0.0
    max_ds = max_dt = max_dyaw = max_bound = 0.0
    for prev, curr in zip(track, track[1:]):
        t, x, y, yaw, _, _ = prev
        dt, dx, dy = curr[0] - t, curr[1] - x, curr[2] - y
        if dt < 0:
            raise ValueError("non-monotone odometry timestamps")
        ds, dyaw = math.hypot(dx, dy), _delta(curr[3] - yaw)
        max_ds, max_dt = max(max_ds, ds), max(max_dt, dt)
        max_dyaw = max(max_dyaw, abs(dyaw))
        # Use center displacement, even when the command changed at an endpoint.
        mid = yaw + dyaw / 2
        if dx * math.cos(mid) + dy * math.sin(mid) < 0:
            reverse += ds
        else:
            forward += ds

        # Center motion plus the arc of the most distant corner bounds
        # motion of every vehicle point, including during in-place turns.
        bound = ds + RADIUS * abs(dyaw)
        pieces = max(1, math.ceil(bound / POINT_STEP))
        max_bound = max(max_bound, bound / pieces)
        checked += pieces
        for k in range(1, pieces + 1):
            u = k / pieces
            if k == pieces:
                gap = _gap(curr[1], curr[2], curr[3], walls)
                observed_contacts += int(gap <= EPS)
            else:
                gap = _gap(x + dx * u, y + dy * u, yaw + dyaw * u, walls)
            contacts += int(gap <= EPS)
            if gap < min_gap:
                min_gap, closest_t = gap, t + dt * u

    _, x, y, yaw, _, _ = track[-1]
    sx, sy, sa = world.START
    gx, gy, ga = world.GOAL
    pos_err = math.hypot(x - gx, y - gy)
    yaw_err = abs(_delta(yaw - ga))
    lower_bound = max(0.0, min_gap - EPS - max_bound / 2)
    return {
        "no_bay": bool(no_bay),
        "actions": len(steps)-1,
        "max_cardinal_scan_error_m": scan_error,
        "vehicle_length_m": 2 * HALF_LENGTH,
        "vehicle_width_m": 2 * HALF_WIDTH,
        "wall_boxes": len(walls),
        "samples": len(track),
        "interpolated_samples": checked - len(track),
        "duration_s": track[-1][0] - first_t,
        "steps": sum(counts.values()),
        "action_counts": dict(counts),
        "last_reason": reason,
        "initial_error_m": math.hypot(x0 - sx, y0 - sy),
        "initial_yaw_error_rad": abs(_delta(yaw0 - sa)),
        "final_error_m": pos_err,
        "final_yaw_error_rad": yaw_err,
        "reached": pos_err < 0.05 and yaw_err < 0.02,
        "forward_m": forward,
        "reverse_m": reverse,
        "max_sample_gap_m": max_ds,
        "max_sample_gap_s": max_dt,
        "max_sample_yaw_gap_rad": max_dyaw,
        "max_checked_point_motion_m": max_bound,
        "collisions": contacts,
        "odom_collision_samples": observed_contacts,
        "min_clearance_m": lower_bound,
        "sampled_clearance_lower_bound_m": max(0.0, min_gap - EPS),
        "closest_checked_t": closest_t,
        "certified_clear_interpolation": lower_bound > 0,
        "clearance_method": (
            "Separating-axis gap lower bound minus half the maximum point-motion "
            "bound for piecewise linear XY and shortest-angle yaw. Collisions "
            "count checked poses with contact, including inserted samples."
        ),
    }


def record(path, no_bay=False):
    result = audit(path, no_bay)
    text = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    (Path(path) / "audit.json").write_text(text + "\n", encoding="utf-8")
    if not result["certified_clear_interpolation"] or result["collisions"]:
        raise ValueError('wall contact or clearance not certified')
    if result["initial_error_m"] > .01 or result["initial_yaw_error_rad"] > .002:
        raise ValueError('incorrect starting pose')
    if result["reached"] != (result["last_reason"] == "reached"):
        raise ValueError('terminal decision disagrees with measured goal pose')
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--no-bay", action="store_true")
    args = parser.parse_args()
    print(json.dumps(record(args.path, args.no_bay), indent=2))
