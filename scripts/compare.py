"""Collect T17 fixed-frame, independent-loop and separate truth-reference results."""
import argparse
import csv
import io
from pathlib import Path
import subprocess


def validate(rows, quick=False):
    policies = {'dense', 'mean2d', 'max2d', 'xytheta'}
    expected = set()
    for scene in 'ABCD':
        expected.update((scene, 'frame', p) for p in policies)
        if not quick or scene == 'A':
            expected.update((scene, 'loop', p) for p in policies)
            expected.add((scene, 'oracle', 'truth_dense'))
        frame = [r for r in rows if r['scene'] == scene and r['mode'] == 'frame']
        if len({r['map_hash'] for r in frame}) != 1 or any(int(r['unobserved']) for r in frame):
            raise ValueError(f'{scene}: unequal or insufficient shared observation')
        denominators = {int(r['required']) for r in rows if r['scene'] == scene}
        if denominators != {1 if scene == 'B' else 2}:
            raise ValueError(f'{scene}: inconsistent ordered-pair reference')
    if len(rows) != len(expected) or {(r['scene'], r['mode'], r['policy']) for r in rows} != expected:
        raise ValueError('missing or duplicate experiment')
    if len({(r['seed'], r['expansion_limit'], r['step_limit']) for r in rows}) != 1:
        raise ValueError('unequal experiment parameters')
    for r in rows:
        if (r['mode'] == 'oracle') != (r['map_hash'] == 'truth'):
            raise ValueError('mislabelled oracle')
        if int(r['invalid']) or int(r['false_links']) or int(r['kept']) > int(r['required']):
            raise ValueError(f'invalid trajectory or directed channel: {r}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', type=Path, default=Path('build/offline/compare'))
    parser.add_argument('--output', type=Path, default=Path('build/compare/baselines.csv'))
    parser.add_argument('--quick', action='store_true', help='all frame queries, loops on A only')
    args = parser.parse_args()
    command = [str(args.exe.resolve())] + (['--quick'] if args.quick else [])
    data = subprocess.check_output(command, text=True)
    rows = list(csv.DictReader(io.StringIO(data)))
    validate(rows, args.quick)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(data, encoding='utf-8')
    print(f'{len(rows)} runs -> {args.output}')


if __name__ == '__main__':
    main()
