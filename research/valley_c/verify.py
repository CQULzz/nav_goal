"""Independently replay the AEDE valley C and no-bay simulation archives.

Both builds receive only the mission and the archived laser observations.
World geometry is used for post-run checks and never sent to either build.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np

from audit import audit
from run import raster
from world import START, GOAL, boxes

FIELDS = ('action', 'reason', 'frontier_x', 'frontier_y', 'target_x',
          'target_y', 'target_yaw', 'version', 'hubs', 'edges')


def same_value(left, right):
    if left == right:
        return True
    try:
        return math.isclose(float(left), float(right), rel_tol=0, abs_tol=1e-7)
    except ValueError:
        return False


def check(directory, no_bay, bridge):
    with (directory/'steps.csv').open(encoding='utf-8', newline='') as fp:
        records = list(csv.DictReader(fp))
    report = audit(directory, no_bay)
    if report != json.loads((directory/'audit.json').read_text(encoding='utf-8')):
        raise ValueError(f'{directory.name}: audit does not match recorded data')
    if (not report['certified_clear_interpolation'] or report['collisions']
            or report['initial_error_m'] > .01 or report['initial_yaw_error_rad'] > .002
            or report['reached'] != (report['last_reason'] == 'reached')):
        raise ValueError(f'{directory.name}: invalid trajectory or terminal state')
    stream = [' '.join(map(str, (*START,*GOAL)))]
    walls = boxes(no_bay)
    extra_walls = 0
    with np.load(directory/'scans.npz') as scans:
        meta = {k: float(scans[k]) for k in scans.files if k != 'ranges'}
        for n, (row, ranges) in enumerate(zip(records, scans['ranges'])):
            pose = [float(row[k]) for k in ('x', 'y', 'yaw')]
            scan = SimpleNamespace(ranges=ranges, **meta)
            cells, wall = raster(scan, pose)
            if not same_value(row['wall_m'], str(wall)):
                raise ValueError(f'{directory.name}: forward ray disagreement at {n}')
            lines = [f'{i} {j} {w}' for i,j,w in cells]
            if not n:
                initial_hash = hashlib.sha256(('\n'.join(lines)).encode('ascii')).hexdigest()
            stream.append(' '.join(map(str, (row['t'], *pose, len(cells)))))
            stream.extend(lines)
            for i,j,w in cells:
                x, y = (i+.5)/5, (j+.5)/5
                occupied = any(x0 <= x < x1 and y0 <= y < y1 for x0,y0,x1,y1 in walls)
                if occupied and not w:
                    raise ValueError(f'{directory.name}: observed free in a wall at {n}, {(i,j)}')
                extra_walls += int(w and not occupied)
    output = subprocess.check_output([str(bridge.resolve())], input='\n'.join(stream)+'\n',
                                     text=True, timeout=120).splitlines()
    if len(output) != len(records):
        raise ValueError(f'{directory.name}: wrong number of decisions')
    for row, line in zip(records, output):
        values = line.split()
        if len(values) != len(FIELDS):
            raise ValueError('wrong number of planner output fields')
        for key, value in zip(FIELDS, values):
            if not same_value(row[key], value):
                raise ValueError(f'{directory.name}: mismatch at {row["step"]}, {key}')
    pivots = [r for r in records if r['action'] == 'pivot']
    return dict(case=directory.name, actions=report['actions'],
                first_reverse=next((r['step'] for r in records if r['action']=='reverse'), None),
                pivots=len(pivots), first_pivot_y_m=pivots[0]['y'] if pivots else None,
                **{k:report[k] for k in ('reached','last_reason','forward_m','reverse_m',
                   'final_error_m','final_yaw_error_rad','min_clearance_m','collisions',
                   'samples','duration_s','max_cardinal_scan_error_m')},
                decisions=len(records), extra_wall_cells=extra_walls,
                initial_map_sha256=initial_hash)


def sequence(directory):
    with (directory / 'steps.csv').open(encoding='utf-8', newline='') as fp:
        return [(r['action'], r['reason']) for r in csv.DictReader(fp)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--original', type=Path, required=True, help='original bridge executable')
    parser.add_argument('--fixed', type=Path, required=True, help='fixed bridge executable')
    parser.add_argument('--repeat', type=Path, help='second pair of fixed runs to compare')
    parser.add_argument('--expect-fix', action='store_true',
                        help='also require baseline stall, autonomous reverse, turn and no-bay stop')
    args = parser.parse_args()
    rows = [check(args.root / (policy + '_' + variant), variant=='CNoBay', exe)
            for policy,exe in (('original',args.original),('fixed',args.fixed))
            for variant in ('C','CNoBay')]
    if args.repeat:
        for case in ('fixed_C', 'fixed_CNoBay'):
            repeat = check(args.repeat / case, case == 'fixed_CNoBay', args.fixed)
            repeat['case'] = 'repeat_' + case
            rows.append(repeat)
            if sequence(args.root / case) != sequence(args.repeat / case):
                raise ValueError(f'{case}: changed decisions on repeat')
    if len({r['initial_map_sha256'] for r in rows}) != 1:
        raise ValueError('initial observations differ across trials')
    if args.expect_fix:
        old, old_control, improved, control = rows[:4]
        if any(r['reached'] or r['actions'] or r['last_reason'] != 'no_reachable_frontier'
               for r in (old, old_control)):
            raise ValueError('the legacy startup failure was not reproduced')
        if (not improved['reached'] or improved['first_reverse'] != '0' or improved['pivots'] != 4
                or float(improved['first_pivot_y_m']) >= 10 or improved['actions'] != 14
                or abs(improved['reverse_m'] - 16) > .05 or abs(improved['forward_m'] - 4) > .05):
            raise ValueError('did not escape by reversing to the bay and turning')
        if (control['reached'] or control['pivots'] or control['first_reverse'] != '0'
                or control['last_reason'] != 'no_frontier' or control['actions'] != 9
                or abs(control['reverse_m'] - 18) > .05 or control['forward_m'] > .01):
            raise ValueError('no-bay control did not demonstrate a safe stop without turning')
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0], lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)


if __name__ == '__main__':
    main()
