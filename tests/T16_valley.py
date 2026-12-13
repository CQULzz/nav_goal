"""Blind-start paired episodes. No forced observations, waypoints or retreat requests."""
import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile


def check(ok, tag):
    if not ok:
        raise AssertionError(tag)


def episode(folder, scene):
    cmd = [sys.argv[1], "--scene", scene, "--seed", "42", "--steps", "60", "--output", folder]
    header, data = csv.reader(subprocess.check_output(cmd, text=True).splitlines())
    summary = dict(zip(header, data))
    with (folder / f"{scene}.csv").open(encoding="utf-8") as stream:
        trace = list(csv.DictReader(stream))
    check(summary["forced_steps"] == "0" and summary["state"] != "budget", summary)
    check(trace[0]["action"] == "reverse" and trace[0]["reason"] == "rear_frontier", trace[0])
    check(trace[0]["risky"] == "1", "no known turnaround at startup")
    check(all(r["known_ok"] == r["truth_ok"] == "1" for r in trace), "unverified motion")
    check(all(r["reason"] != "forced_prefix" for r in trace), "scripted prefix")
    check(all(abs(float(r["yaw"]) - math.pi / 2) < 1e-7 and r["action"] == "reverse"
              for r in trace if float(r["y"]) >= 10), "turned before finding room")
    return trace


with tempfile.TemporaryDirectory() as tmp:
    a = episode(Path(tmp), "C")
    b = episode(Path(tmp), "C_no_bay")
    reveal = next(i for i, (x, y) in enumerate(zip(a, b)) if x["frame_hash"] != y["frame_hash"])
    check(reveal >= 4, "unexpected early revelation")
    for x, y in zip(a[:reveal], b[:reveal]):
        check(all(x[k] == y[k] for k in x if k != "scene"), "hidden map influenced decision")
    last = a[-1]
    check(last["state"] == "reached" and math.dist([float(last["x"]), float(last["y"])],
          [14.9, 4.1]) < .05 and abs(float(last["yaw"]) - 1.5*math.pi) < .02, last)
    check(abs(abs(sum(float(r["turn"]) for r in a)) - math.pi) < 1e-7, "no turnaround")
    check(b[-1]["state"] == "stopped" and b[-1]["reason"] == "no_frontier"
          and b[-1]["action"] == "stop" and abs(float(b[-1]["y"]) - 6.1) < .05, b[-1])
    check(all(r["action"] == "reverse" for r in b[:-1])
          and all(abs(float(r["yaw"]) - math.pi / 2) < 1e-7 for r in b), "no-bay motion")
