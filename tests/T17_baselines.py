"""Exercise both planning modes, including the forbidden reverse direction."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as d:
    result = Path(d) / 'out.csv'
    subprocess.run([sys.executable, str(root/'scripts/compare.py'), '--exe', sys.argv[1],
                    '--quick', '--output', str(result)], check=True)
    with result.open(encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    def get(mode, scene, policy):
        r, = [r for r in rows if (r['mode'], r['scene'], r['policy']) == (mode, scene, policy)]
        return r
    for s in 'ABCD':
        common = [r for r in rows if r['mode'] == 'frame' and r['scene'] == s]
        assert len(common) == 4 and len({r['map_hash'] for r in common}) == 1
        assert all(int(r['required']) == (1 if s == 'B' else 2) for r in common)
        assert all(r['false_links'] == '0' and r['invalid'] == '0' for r in common)
        for policy in ('dense', 'xytheta', 'max2d'):
            r = get('frame', s, policy)
            assert r['kept'] == r['required'] and float(r['cost']) > 0, r
        assert get('frame', s, 'mean2d')['kept'] == ('0' if s in 'BC' else '2')
    for p in ('dense', 'xytheta', 'max2d', 'mean2d'):
        r = get('loop', 'A', p)
        assert r['state'] == 'reached' and r['steps'] == '10' and r['invalid'] == '0', r
        assert abs(float(r['cost']) - 20/.9) < 1e-6, r
    assert get('oracle', 'A', 'truth_dense')['map_hash'] == 'truth'
