"""Exercise the actual command and renderer, without reading committed results."""
import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

PLOT = Path(__file__).resolve().parents[1] / "scripts" / "plot_mvp.py"


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def delta(a, b):
    return math.remainder(a - b, 2 * math.pi)


def pose(row, prefix=""):
    return tuple(float(row[prefix + k]) for k in ("x", "y", "yaw"))


def aligned(a, b):
    return math.dist(a[:2], b[:2]) < 2e-8 and abs(delta(a[2], b[2])) < 2e-9


def audit(row, planner, trace):
    name = row["scene"]
    if row[planner] != "feasible":
        check(row[planner] == "blocked" and row[planner+"_reason"] == "no_path",
              f"{name} {planner} unexpected failure")
        check(not trace and row[planner+"_cost"] == "na", "failed route leaked")
        return
    check(row[planner+"_reason"] == "none" and float(row[planner+"_cost"]) > 0, "invalid price")
    check(trace and aligned(pose(trace[0]), pose(row, "start_")), "wrong start")
    check(aligned(pose(trace[-1]), pose(row, "goal_")), "wrong goal")
    prev = trace[0]
    for sample in trace[1:]:
        a, b = pose(prev), pose(sample)
        if prev["segment"] != sample["segment"]:
            check(aligned(a, b), "discontinuous joint")
        elif sample["action"] == "P":
            check(math.dist(a[:2], b[:2]) == 0 and 0 < abs(delta(b[2], a[2])) < .031, "pivot")
        else:
            d = math.dist(a[:2], b[:2])
            dot = (b[0]-a[0])*math.cos(a[2]) + (b[1]-a[1])*math.sin(a[2])
            check(0 < d <= .040001 and abs(dot) > .99*d, "travel sampling")
            check(sample["action"] == ("F" if dot > 0 else "R"), "displacement vs body heading")
        prev = sample
    if planner == "sparse":
        check(int(row["commands"]) == int(trace[-1]["segment"]) + 1, "command count")
    if name in ("C", "C_exit") and planner == "sparse":
        actions = "".join(r["action"] for r in trace)
        check(actions == "R"*actions.count("R") + "P"*actions.count("P") + "F"*actions.count("F")
              and set(actions) == set("RPF"), "expected retreat, pivot and forward")
        for r in trace:
            x, y, yaw = pose(r)
            if r["action"] == "P":
                check(6 < y < 10, "turned outside bay")
            else:
                north = r["action"] == "R"
                check(abs(x-14.9) < 1e-7 and abs(delta(yaw, math.pi/2 if north else -math.pi/2)) < 1e-7,
                      "incorrect heading while retreating or leaving")


def verify(binary, directory):
    subprocess.run([binary, "all", directory], check=True)
    svg = directory / "mvp.svg"
    subprocess.run([sys.executable, PLOT, directory, svg], check=True)
    panels = {n.get("data-scene"): n for n in ET.parse(svg).findall(".//*[@data-scene]")}

    def read(name):
        with (directory / (name + ".csv")).open(encoding="utf-8", newline="") as f:
            return list(csv.DictReader(f))

    rows = read("mvp")
    names = {"A", "B", "C", "C_exit", "C_no_bay", "D"}
    check(len(rows) == len(names) and {r["scene"] for r in rows} == names == set(panels), "cases")
    hubs, edges, trace, terrain = map(read, ("hubs", "edges", "trace", "terrain"))
    for row in rows:
        scene = row["scene"]
        panel = panels[scene]
        ids = {h["id"] for h in hubs if h["scene"] == scene}
        roads = [e for e in edges if e["scene"] == scene]
        check(len(ids) == int(row["hubs"]) > 0 and len(roads) == int(row["edges"]) > 0, "graph counts")
        check(all(e["from"] in ids and e["to"] in ids for e in roads), "missing endpoint")
        for planner in ("sparse", "dense"):
            samples = [r for r in trace if r["scene"] == scene and r["planner"] == planner]
            audit(row, planner, samples)
            paths = panel.findall(f".//*[@data-planner='{planner}']")
            check(len(paths) == len({r["segment"] for r in samples}), "rendered segments")
            if scene == "C_no_bay":
                check(not samples, "false escape")
            elif scene != "D" or planner == "dense":
                check(samples, "missing positive control")
        if scene.startswith("C"):
            check(aligned(pose(row, "start_"), (14.9, 24.1, math.pi/2)) and
                  aligned(pose(row, "goal_"), (14.9, 4.1, -math.pi/2)), "changed C query")
            tiles = [t for t in terrain if t["scene"] == scene]
            grass = sum(float(t["width"])*float(t["height"]) for t in tiles if t["kind"] == "grass")
            check(grass == {"C": 80, "C_exit": 40, "C_no_bay": 0}[scene], "bay extent")
    panel = panels["C_exit"]
    check(any({h.get("data-mask") for h in group} == {"4", "64"}
              for group in panel.findall(".//*[@data-split]")), "split components")
    arrows = [(n.get("data-arrow"), float(n.get("transform").split("rotate(")[1].rstrip(")")))
              for n in panel.findall(".//*[@data-arrow]")]
    expected = [("heading", -90), ("displacement", 90), ("heading", 90), ("displacement", 90)]
    check(len(arrows) == 4 and all(a == b and abs(math.remainder(x-y, 360)) < .01
                                  for (a, x), (b, y) in zip(arrows, expected)),
          "reverse facing north and forward facing south")
    paths = panel.findall(".//*[@data-planner='sparse']")
    check(len({p.get("stroke") for p in paths}) == 3, "action colors")
    print((directory / "mvp.csv").read_text(encoding="utf-8"), end="")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        verify(sys.argv[1], Path(tmp))
