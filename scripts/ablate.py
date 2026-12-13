"""Paired T18 ablations on frozen observations, without external simulation."""

import argparse
import csv
import hashlib
import json
import math
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "configs/ablation_v1.json"
PARAMS = "split portal directed turnaround trap delta_m stretch noise_pct headings".split()
METRICS = (
    "map_digest dropped_components portals turn_sites candidates rejected_passes admission_expanded "
    "hubs edges route_reason route_audit route_ok plan_cost truth_cost reverse_m "
    "frontier_reason frontiers risky_candidates penalty_sum selected_hub selected_risky selected_score "
    "frontier_audit frontier_ok local_feasible local_bin local_score local_audit local_ok"
).split()
FIELDS = ["version", "variant", "scene", "seed", "config_sha256", *PARAMS, *METRICS]


def variants(cfg):
    base = cfg["base"]
    if set(base) != set(PARAMS) or len(set(cfg["seeds"])) < 3:
        raise ValueError("missing control parameters or paired seeds")
    result = {"full": base}
    for name, edits in cfg["variants"].items():
        if len(edits) != 1 or name == "full":
            raise ValueError(f"{name}: expected exactly one changed factor")
        key, value = next(iter(edits.items()))
        if key not in base or base[key] == value:
            raise ValueError(f"{name}: unknown or unchanged factor")
        result[name] = {**base, key: value}
    for key in PARAMS[:5]:
        if not base[key] or result["no_" + key][key] is not False:
            raise ValueError(f"{key}: missing off control")
    return result


def jobs(cfg, quick):
    settings = variants(cfg)
    if quick:
        # Includes each ablation, a corridor with a turn site, paired traps
        # and a grassland target between two 45-degree bins.
        subset = {"A": ["full", "half_bin"], "B": ["full", "no_trap"],
                  "C": ["full", "no_split", "no_portal", "no_directed", "no_turnaround"],
                  "D": ["full"]}
        for scene, names in subset.items():
            for name in names:
                yield name, scene, cfg["seeds"][1], settings[name]
    else:
        for scene in "ABCD":
            for seed in cfg["seeds"]:
                for name, params in settings.items():
                    yield name, scene, seed, params


def signature(params):
    digest = hashlib.sha256(json.dumps(params, sort_keys=True).encode()).hexdigest()
    args = [int(params[k]) if type(params[k]) is bool else params[k] for k in PARAMS]
    return digest, list(map(str, args))


def run(exe, version, job):
    name, scene, seed, params = job
    digest, args = signature(params)
    output = subprocess.check_output([str(exe), scene, str(seed), *args], text=True)
    row = [version, name, scene, str(seed), digest, *args, *output.strip().split(",")]
    if len(row) != len(FIELDS):
        raise RuntimeError(f"{job}: malformed ablate output")
    return dict(zip(FIELDS, row))


def check_design(rows, cfg, quick=False):
    expected = list(jobs(cfg, quick))
    if len(expected) != len(rows):
        raise ValueError("incomplete experiment matrix")
    for row, (name, scene, seed, params) in zip(rows, expected):
        digest, args = signature(params)
        if [row[k] for k in FIELDS[:5+len(PARAMS)]] != [
                cfg["version"], name, scene, str(seed), digest, *args]:
            raise ValueError(f"unexpected configuration in {scene} {name} {seed}")
    if not quick:
        required = {"delta_m": {3, 5, 8}, "stretch": {1.15, 1.3, 1.5},
                    "noise_pct": {0, 10, 20}, "headings": {8, 16}}
        for key, levels in required.items():
            if not levels.issubset({float(row[key]) for row in rows}):
                raise ValueError(f"missing sweep for {key}")


def validate(rows):
    lookup = {(r["scene"], r["seed"], r["variant"]): r for r in rows}
    if not rows or len(lookup) != len(rows):
        raise ValueError("empty or repeated measurement")
    for (scene, seed, name), r in lookup.items():
        full = lookup[scene, seed, "full"]
        changed = [p for p in PARAMS if full[p] != r[p]]
        if len(changed) != int(name != "full"):
            raise ValueError(f"{name}: uncontrolled parameters")
        if (full["map_digest"] != r["map_digest"]) != (changed == ["noise_pct"]):
            raise ValueError(f"{name}: unpaired map digest")
        for scope in ("route", "frontier", "local"):
            expected = "1" if r[scope + "_audit"] == "none" else "0"
            if r[scope + "_ok"] != expected:
                raise ValueError(f"{scope}: failed independent replay counted as success")
        for key in ("plan_cost", "truth_cost", "reverse_m", "selected_score", "local_score"):
            if not math.isfinite(float(r[key])):
                raise ValueError(f"{key}: nonfinite metric")
        if (float(r["truth_cost"]) >= 0) != (r["route_ok"] == "1"):
            raise ValueError("route audit and cost disagree")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, default=ROOT / "build/offline/ablate")
    parser.add_argument("--output", type=Path, default=ROOT / "build/ablation.csv")
    parser.add_argument("--quick", action="store_true")
    parser.add_argument("--jobs", type=int, default=1, help="independent concurrent processes")
    args = parser.parse_args()
    cfg = json.loads(CONFIG.read_text(encoding="utf-8"))
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(lambda job: run(args.exe.resolve(), cfg["version"], job),
                             jobs(cfg, args.quick)))
    check_design(rows, cfg, args.quick)
    validate(rows)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(rows)} paired observations written to {args.output}")


if __name__ == "__main__":
    main()
