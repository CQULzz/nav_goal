"""A round trip must fail on altered numbers, identity, and missing references."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import benchmark
import delivery
from reproduce import match, match_timing


def rejects(fn, *args):
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError("accepted damaged evidence")


delivery.audit()
report = delivery.REPORT.read_text(encoding="utf-8")
assert delivery.render(report) == report
bad = report.replace("| dense |", "| deleted |", 1)
assert bad != report and delivery.render(bad) == report
bad = report.replace("| 7/7 |", "| 8/7 |", 1)
assert bad != report and delivery.render(bad) == report
rejects(delivery.render, report.replace("<!-- metrics:online -->", ""))
rejects(delivery.links, delivery.REPORT, "[bad](runs/T20/no_such_data.csv)")
rejects(delivery.links, delivery.REPORT, "[escape](../../other.md)")
rows = delivery.table("T16/D_free.csv")
keys = ["scene", "step"]
match(rows[2:5], rows, keys)
rejects(match, [], rows, keys)
rejects(match, [rows[0], rows[0]], rows, keys)
for key in ("scene", "step", "frame_hash", "x", "action", "truth_ok"):
    rejects(match, [dict(rows[0], **{key: "999999"})], rows, keys)
raw = delivery.table("T17/baselines.csv")
rejects(delivery.comparison, raw[:-1])
rejects(delivery.comparison, [dict(raw[0], map_hash="wrong")] + raw[1:])
rejects(delivery.factors, delivery.table("T18/ablation.csv")[:-1])
timings = delivery.table("T19/timing.csv")
rejects(delivery.timings, [dict(timings[0], total_cpu_us="0")] + timings[1:])

# Quick scheduling renumbers cases. A new run must have its own timestamp.
lookup = {tuple(row[k] for k in ("size_m", "difficulty", "seed", "planner")): row
          for row in timings}
quick = [dict(lookup[k], order=str(i), started_utc="2026-01-01T00:00:00+00:00")
         for i, k in enumerate(benchmark.schedule(True), 1)]
match_timing(quick)
rejects(match_timing, [dict(quick[0], started_utc="2026-01-01")] + quick[1:])
rejects(match_timing, [dict(quick[0], cost="1000000")] + quick[1:])
