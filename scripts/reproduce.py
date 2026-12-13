"""Offline reproduction of fixed samples. Generated files stay in build/."""
import argparse
import math
from pathlib import Path
import subprocess
import sys
import tempfile

import ablate
import benchmark
import bootstrap
import compare
import delivery

ROOT = bootstrap.ROOT


def match(sample, reference, keys, skip=()):
    """Compare a strict subset by identity, never by CSV row or process order."""
    def key(row):
        return tuple(row[k] for k in keys)
    expected = {key(row): row for row in reference}
    if (not sample or len(expected) != len(reference)
            or len({key(row) for row in sample}) != len(sample)):
        raise ValueError("empty sample or ambiguous identity")
    for row in sample:
        old = expected.get(key(row))
        if not old or row.keys() != old.keys():
            raise ValueError(f"unexpected sample or columns {key(row)}")
        for name, value in row.items():
            if name in skip or old[name] == value:
                continue
            # Never use approximate equality for counts, hashes or identifiers.
            if name in delivery.REAL_FIELDS:
                if math.isclose(float(value), float(old[name]), rel_tol=1e-8, abs_tol=1e-7):
                    continue
            raise ValueError(f"{key(row)}: {name} {value!r} differs from {old[name]!r}")


def exe(name):
    for folder in (bootstrap.BUILD / "Debug", bootstrap.BUILD):
        for ext in ("", ".exe"):
            path = folder / (name + ext)
            if path.is_file():
                return str(path)
    raise FileNotFoundError(f"no executable {name} in {bootstrap.BUILD}")


def match_timing(timings):
    # Check wall-clock timestamps and paired order within each new batch.
    # Neither is an identity field across the full and reduced schedules.
    benchmark.validate(timings, True)
    environment = {"machine", "compiler", "build_type", "order", "peak_rss_kib", "started_utc"}
    match(timings, delivery.table("T19/timing.csv"),
          ["size_m", "difficulty", "seed", "planner"],
          environment | {k for k in timings[0] if k.endswith("_us")})


def samples(out):
    def run(*args):
        print("+", *args, flush=True)
        subprocess.run(args, cwd=ROOT, check=True)

    def small(script, binary):
        path = out / (script + ".csv")
        run(sys.executable, ROOT / f"scripts/{script}.py", "--exe", exe(binary),
            "--quick", "--output", path)
        return delivery.read(path)

    run(exe("mvp"), "C", out / "static")
    static = delivery.read(out / "static/mvp.csv")
    if [r["scene"] for r in static] != ["C"]:
        raise ValueError("missing static sample")
    match(static, delivery.table("T9/mvp.csv"), ["scene"])
    run(sys.executable, ROOT / "scripts/replay.py", "--binary", exe("replay"),
        "--scene", "D_free", "--seed", "42", "--steps", "100", "--output", out / "online")
    online = delivery.read(out / "online/episodes.csv")
    if [r["scene"] for r in online] != ["D_free"]:
        raise ValueError("missing online sample")
    match(online, delivery.table("T16/episodes.csv"), ["scene"])
    trace = delivery.read(out / "online/D_free.csv")
    archived = delivery.table("T16/D_free.csv")
    if len(trace) != len(archived):
        raise ValueError("missing online steps")
    match(trace, archived, ["scene", "step"])
    baselines = small("compare", "compare")
    compare.validate(baselines, True)
    match(baselines, delivery.table("T17/baselines.csv"),
          ["scene", "seed", "mode", "policy"], {"planner_ms"})
    variants = small("ablate", "ablate")
    ablate.check_design(variants, delivery.config(), quick=True)
    ablate.validate(variants)
    match(variants, delivery.table("T18/ablation.csv"), ["scene", "seed", "variant"])
    timings = small("benchmark", "benchmark")
    match_timing(timings)
    print(f"Replayed C, D_free ({len(trace)} rows), {len(baselines)} comparisons, "
          f"{len(variants)} ablations and {len(timings)} timing runs.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit-only", action="store_true", help="check archived evidence only")
    args = parser.parse_args()
    delivery.audit()
    if not args.audit_only:
        subprocess.run([sys.executable, ROOT / "scripts/bootstrap.py", "--verify"], cwd=ROOT,
                       check=True)
        with tempfile.TemporaryDirectory(prefix="reproduce-", dir=ROOT / "build") as tmp:
            samples(Path(tmp))
        delivery.audit()
    print("Delivery audit passed.")


if __name__ == "__main__":
    main()
