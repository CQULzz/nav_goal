"""Exercise measured runs, including timeouts, and guard the accounting and pairing."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import benchmark as bench  # noqa: E402


def must_reject(rows):
    try:
        bench.validate(rows, quick=True)
    except ValueError:
        return
    raise AssertionError("invalid batch accepted")


def main():
    exe = Path(sys.argv[1]).resolve()
    with tempfile.TemporaryDirectory() as directory:
        timing, report = [Path(directory) / name for name in ("timing.csv", "performance.md")]
        subprocess.run([sys.executable, str(ROOT / "scripts/benchmark.py"), "--exe", str(exe),
                        "--output", str(timing), "--quick", "--report", str(report)], check=True)
        with timing.open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        bench.validate(rows, quick=True)
        assert len(rows) == 4 and all(r["state"] == "reached" for r in rows)
        assert report.read_text(encoding="utf-8") == bench.report(rows, quick=True)
        for planner in ("sparse", "dense"):
            near, far = [next(r for r in rows if r["difficulty"] == d and r["planner"] == planner)
                         for d in ("near", "far")]
            assert 0 < float(near["retreat_m"]) < float(far["retreat_m"])
            assert 0 < float(near["reverse_m"]) < float(far["reverse_m"])
            assert int(near["replans"]) > 0 and int(far["pivots"]) == 4
        assert all(float(r["build_wall_us"]) > 0 and float(r["maintain_wall_us"]) > 0
                   for r in rows if r["planner"] == "sparse")
        assert all(float(r["build_wall_us"]) == float(r["maintain_wall_us"]) == 0
                   for r in rows if r["planner"] == "dense")
        for pair in (rows[:2], rows[2:]):
            for field in ("bay_x_m", "sim_m", "retreat_m", "cost"):
                assert pair[0][field] == pair[1][field], (field, pair)
        assert bench.percentile([10, 9, 4, 7], 50) == "7.000000"
        assert bench.percentile([10, 9, 4, 7], 95) == "10.000000"
        assert len(list(bench.schedule(quick=False))) == 60
        must_reject(rows[:-1])
        for field, wrong in (("seed", "1234"), ("query_p95_us", "0"), ("compiler", "other"),
                             ("total_wall_us", "0"), ("total_cpu_us", "nan"),
                             ("step_limit", "1"), ("replans", "0"), ("bay_x_m", "0")):
            must_reject([{**rows[0], field: wrong}] + rows[1:])
        # The budgets are deliberate, so a timeout must not be silently dropped.
        for args, state, reason in ((["1", "5000"], "timeout", "expansion_limit"),
                                    (["10000", "1"], "failed", "step_limit")):
            out = subprocess.check_output(
                [str(exe), "30", "near", "42", "dense", *args, "60000"], text=True)
            row, = csv.DictReader(out.splitlines())
            assert (row["state"], row["reason"]) == (state, reason), row
            assert int(row["queries"]) >= 1 and float(row["total_wall_us"]) > 0


if __name__ == "__main__":
    main()
