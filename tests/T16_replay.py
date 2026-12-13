"""Run real sensor-to-step episodes in a fresh directory without loading references."""
import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "replay.py"
SCENES = ["A", "B", "D", "D_free", "sealed", "U"]


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def rows(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def pose(row, prefix=""):
    return tuple(float(row[prefix + name]) for name in ("x", "y", "yaw"))


def same(a, b):
    return math.dist(a[:2], b[:2]) < 1e-7 and abs(math.remainder(a[2] - b[2], 2*math.pi)) < 1e-7


def audit(summary, trace):
    name = summary["scene"]
    steps = int(summary["steps"])
    require(0 < steps <= int(summary["budget"]) and len(trace) == steps + 1, name + " step budget")
    require(summary["known_violations"] == summary["truth_violations"] == "0", "illegal sweep")
    require(trace[0]["version"] == "1" and int(trace[0]["observed"]) > 0, "first observation")
    require(trace[0]["frontier_x"] != "na" or trace[0]["reason"] == "forced_prefix",
            "unexpected route before exploring")
    require(int(trace[0]["hubs"]) < int(trace[-1]["hubs"]), "graph never grew")
    require(summary["seed"] == "42" and float(summary["range_m"]) == 5.3, "run settings")
    forced = 10 if name in ("D", "sealed") else 0
    require(int(summary["forced_steps"]) == forced, "incorrect prefix count")
    distance = {"forward": 0., "reverse": 0.}
    pivots = 0
    prev = pose(trace[0])
    version = 0
    elapsed = 0.
    for i, row in enumerate(trace):
        tag = f"{name} step {i}"
        require(row["scene"] == name and row["seed"] == summary["seed"] and
                int(row["step"]) == i and abs(float(row["time_s"]) - elapsed) < 1e-7, tag)
        require(int(row["version"]) >= version and int(row["observed"]) > 0 and
                row["reason"] and row["frame_hash"] and int(row["edges"]) > 0, tag + " telemetry")
        version = int(row["version"])
        require(row["known_ok"] == row["truth_ok"] == "1", tag + " unchecked")
        require((i < forced) == (row["reason"] == "forced_prefix"), tag + " undeclared forcing")
        require((row["frontier_x"] == "na") == (row["frontier_y"] == "na"), tag + " frontier")
        start, end = pose(row), pose(row, "end_")
        require(same(prev, start), tag + " discontinuous")
        action = row["action"]
        length, turn = float(row["length"]), float(row["turn"])
        if i == steps:
            require(action == "stop" and length == turn == 0 and same(start, end), tag + " final move")
            require(row["state"] == summary["state"] and row["reason"] == summary["reason"] and
                    row["version"] == summary["version"], tag + " inconsistent outcome")
            break
        require(row["state"] == "running", tag + " premature stop")
        x, y, yaw = start
        if action == "pivot":
            require(length == 0 and 0 < abs(turn) <= math.pi/4 + 1e-9, tag + " turn")
            require(same(end, (x, y, yaw + turn)), tag + " pivot displaced")
            elapsed += abs(turn) / (math.pi/4)
            pivots += 1
        else:
            require(action in distance and 0 < length <= 2 and turn == 0, tag + " lattice travel")
            ds = -length if action == "reverse" else length
            require(same(end, (x + ds*math.cos(yaw), y + ds*math.sin(yaw), yaw)), tag + " drive")
            distance[action] += length
            elapsed += length
        prev = end
    for action, total in distance.items():
        require(abs(total - float(summary[action + "_m"])) < 1e-8, "distance total")
    require(pivots == int(summary["pivots"]), "turn count")
    if name == "sealed":
        require(steps < int(summary["budget"]) and summary["state"] == "stopped" and
                summary["reason"] == "no_frontier" and not same(prev, pose(summary, "goal_")),
                "sealed case must stop without a time limit or false success")
    else:
        require(summary["state"] == "reached" and same(prev, pose(summary, "goal_")), name + " goal")


def scenarios(traces):
    # D: the forced initial segment ends before the wall comes into view.
    # The free trial must itself enter the valley, detect the wall and back out.
    for name in ("D", "D_free", "sealed"):
        trace = traces[name]
        reveal = next(i for i, row in enumerate(trace) if row["wall_m"] != "na")
        first_back = next(i for i, row in enumerate(trace) if row["action"] == "reverse")
        x, y, yaw = pose(trace[reveal])
        require(reveal > 10 and first_back >= reveal and y > 26 and
                abs(y + float(trace[reveal]["wall_m"]) - 34.1) < 1e-7, "blind end not discovered")
        east = next(i for i, row in enumerate(trace) if float(row["end_x"]) >= 20)
        require(east > first_back and float(trace[east]["y"]) < 8, "missed alternative branch")
        back = [r for r in trace[first_back:east] if r["action"] == "reverse"]
        require(sum(float(r["length"]) for r in back) >= 20 and
                all(abs(float(r["x"]) - x) < 1e-7 and abs(float(r["yaw"]) - yaw) < 1e-7
                    for r in back), "missing genuine reverse retreat")

    # Adjacent worlds differ only at the far end of the alternative branch.
    # Demand a nontrivial autonomous prefix AND an actual sensor divergence.
    a, b = traces["D"], traces["sealed"]
    reveal = next(i for i, (p, q) in enumerate(zip(a, b)) if p["frame_hash"] != q["frame_hash"])
    require(reveal > 10 and any(r["action"] == "reverse" for r in a[:reveal]), "short twin prefix")
    for p, q in zip(a[:reveal], b[:reveal]):
        require(all(p[k] == q[k] for k in p if k != "scene"), "hidden truth influenced decision")
    require(same(pose(a[reveal]), pose(b[reveal])) and a[reveal]["action"] != b[reveal]["action"],
            "control did not distinguish newly observed blockage")
    require(any(10 < float(r["x"]) < 20 and not 8 <= float(r["y"]) < 16
                for r in traces["B"]), "no slope bypass")
    require(not any(10 <= float(r["x"]) < 20 and 8 <= float(r["y"]) < 16
                    for r in traces["B"]), "travel through one-way slope")
    u = traces["U"]
    exit_index = next(i for i, r in enumerate(u) if float(r["y"]) < 8)
    require(any(not 10 <= float(r["x"]) < 20 and float(r["y"]) > 18 for r in u[exit_index:]),
            "did not leave the U and go around it")


def main(binary, directory):
    cmd = [sys.executable, str(SCRIPT), "--binary", binary, "--output", str(directory),
           "--scene", "all", "--seed", "42", "--steps", "100"]
    output = subprocess.check_output(cmd, text=True, encoding="utf-8")
    csv_file = directory / "episodes.csv"
    require(csv_file.read_text(encoding="utf-8") == output, "CSV output differs from export")
    results = rows(csv_file)
    require([r["scene"] for r in results] == SCENES, "incomplete suite")
    traces = {name: rows(directory / f"{name}.csv") for name in SCENES}
    for result in results:
        audit(result, traces[result["scene"]])
    scenarios(traces)
    root = ET.parse(directory / "episode.svg").getroot()
    require(root.tag.endswith("svg") and any(e.get("data-action") == "reverse" for e in root.iter()),
            "missing reverse path in SVG")

    # Independent CLI controls for budget exhaustion, seed and failed input.
    short = [binary, "--output", str(directory / "short"), "--scene", "A", "--steps", "1"]
    for seed in (42, 43):
        subprocess.run(short + ["--seed", str(seed)], check=True, stdout=subprocess.PIPE)
        sample = rows(directory / "short" / "A.csv")
        require(len(sample) == 2 and sample[-1]["state"] == "budget" and
                sample[-1]["reason"] == "step_limit", "step limit not enforced")
        require((sample[0]["frame_hash"] == traces["A"][0]["frame_hash"]) == (seed == 42),
                "seed not used by noisy open field")
    for option in (["--steps", "0"], ["--seed", "-1"], ["--scene", "invalid"]):
        bad = subprocess.run(short + option, capture_output=True)
        require(bad.returncode != 0, "invalid input accepted")
    sys.stdout.write(output)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        main(str(Path(sys.argv[1]).resolve()), Path(temp))
