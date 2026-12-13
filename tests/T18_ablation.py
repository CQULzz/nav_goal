"""Run paired planning cases and reject confounded or unaudited records."""

import copy
import csv
import json
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import ablate


def rejected(fn, arg):
    try:
        fn(arg)
    except ValueError:
        return
    raise AssertionError("bad configuration or result passed validation")


def test_config():
    cfg = json.loads(ablate.CONFIG.read_text(encoding="utf-8"))
    full = list(ablate.jobs(cfg, False))
    assert len(full) == 13 * 4 * 3
    assert set(Counter(name for name, *_ in full).values()) == {12}
    expected = {"delta_m": {3, 5, 8}, "stretch": {1.15, 1.3, 1.5},
                "noise_pct": {0, 10, 20}, "headings": {8, 16}}
    for key, values in expected.items():
        assert {p[key] for _, _, _, p in full} == values
    for edit in ({"split": True}, {"split": False, "portal": False}, {"portal": False}):
        bad = copy.deepcopy(cfg)
        bad["variants"]["no_split"] = edit
        rejected(ablate.variants, bad)


def test_measured(exe):
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "small.csv"
        subprocess.run([sys.executable, str(ablate.ROOT / "scripts/ablate.py"), "--exe", exe,
                        "--output", str(out), "--quick"], check=True)
        with out.open(encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
    ablate.validate(rows)
    cfg = json.loads(ablate.CONFIG.read_text(encoding="utf-8"))
    check = lambda batch: ablate.check_design(batch, cfg, quick=True)
    check(rows)
    rejected(check, rows[:-1])
    rejected(check, [dict(rows[0], config_sha256="x")] + rows[1:])
    assert len(rows) == 10
    lookup = {(r["scene"], r["variant"]): r for r in rows}
    c = lookup["C", "full"]
    assert c["route_ok"] == "1" and float(c["reverse_m"]) > 0
    assert int(c["portals"]) > 0 and int(c["turn_sites"]) > 0
    assert int(lookup["C", "no_split"]["dropped_components"]) > 0
    assert lookup["C", "no_portal"]["portals"] == "0"
    assert lookup["C", "no_portal"]["turn_sites"] == c["turn_sites"]
    assert lookup["C", "no_turnaround"]["turn_sites"] == "0"
    assert int(c["admission_expanded"]) > 0
    plain = lookup["C", "no_directed"]
    assert plain["admission_expanded"] == "0" and plain["hubs"] == plain["candidates"]
    b, off = lookup["B", "full"], lookup["B", "no_trap"]
    assert float(b["penalty_sum"]) > 0 and off["penalty_sum"] == "0"
    assert b["selected_risky"] == "0" and off["selected_risky"] == "1"
    assert b["frontier_ok"] == off["frontier_ok"] == "1"
    a, half = lookup["A", "full"], lookup["A", "half_bin"]
    assert int(half["local_bin"]) % 2 == 1 and half["local_ok"] == "1"
    assert int(half["local_feasible"]) > int(a["local_feasible"])
    assert a["truth_cost"] == half["truth_cost"]  # Only the local planner varies.
    for key, bad_value in (("map_digest", "0"), ("route_audit", "hard_obstacle"),
                           ("truth_cost", "nan"), ("portal", "0")):
        broken = copy.deepcopy(rows)
        next(row for row in broken if row["variant"] == "half_bin")[key] = bad_value
        rejected(ablate.validate, broken)


if __name__ == "__main__":
    test_config()
    test_measured(sys.argv[1])
