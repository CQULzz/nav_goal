"""Run the T16 closed-loop experiments and plot the executed motion on the final observations."""

import argparse
import csv
import io
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from itertools import groupby, takewhile
from pathlib import Path

from plot_mvp import ACTION, INK, LINE, SUB, add, label, path, read


SCENES = {"A": "开阔草地", "B": "单向坡绕行", "D": "窄道盲端与岔路",
          "D_free": "岔路自由选路", "sealed": "封闭目标", "U": "U 形陷阱"}
# Keep the original six-episode T16 batch reproducible. The paired
# valley cases can be requested independently.
T16_BATCH = tuple(SCENES)
SCENES.update(C="盲端自主倒车", C_no_bay="无调头湾")
STATUS = {"reached": "已抵达", "stopped": "已停止", "budget": "预算用尽"}
COLORS = {"forced": "#285fb0", "reverse": ACTION["R"], "pivot": ACTION["P"], "forward": ACTION["F"]}
TERRAIN = {"unknown": "url(#unseen)", "free": "#d1eedc", "valley": "#fefefe",
           "slope": "#f8db91", "wall": "#60758a"}
SIDE = 660


def phase(row):
    return "forced" if row["reason"] == "forced_prefix" else row["action"]


def terrain(svg, cells, scale):
    # Horizontal runs keep the SVG small. Draw only measured cells over the unknown layer.
    pattern = add(add(svg, "defs"), "pattern", id="unseen", width=10, height=10,
                  patternUnits="userSpaceOnUse")
    add(pattern, "rect", width=10, height=10, fill="#f3f6f9")
    path(pattern, "M0 10L10 0", "#e3e9ee", 1)
    add(svg, "rect", width=SIDE, height=SIDE, fill=TERRAIN["unknown"], data_kind="unknown")
    unit = scale / 5
    layer = add(svg, "g", transform=f"translate(0 {SIDE}) scale({unit} {-unit})",
                shape_rendering="crispEdges")
    runs = defaultdict(list)
    for r in cells:
        runs[r["kind"], int(r["j"])].append(int(r["i"]))
    tiles = defaultdict(list)
    for (kind, j), cols in sorted(runs.items()):
        for _, run in groupby(enumerate(sorted(cols)), key=lambda p: p[1]-p[0]):
            indices = [i for _, i in run]
            tiles[kind].append(f"M{indices[0]} {j}h{len(indices)}v1h-{len(indices)}Z")
    for kind, rectangles in tiles.items():
        add(layer, "path", d="".join(rectangles), fill=TERRAIN[kind], data_kind=kind)


def plot_map(svg, summary, trace, cells):
    # Set the viewport using only the measurement indices and queried poses.
    bounds = [float(summary["goal_" + k]) for k in ("x", "y")]
    bounds.extend(float(r[k]) for r in trace for k in ("x", "y"))
    bounds.extend((int(r[k])+1)/5 for r in cells for k in ("i", "j"))
    extent = max(5, math.ceil(max(bounds) / 5) * 5)
    scale = SIDE / extent
    g = add(svg, "g", transform="translate(74 130)")
    terrain(g, cells, scale)
    for tick in range(0, extent+1, 5):
        pos = round(tick * scale, 2)
        path(g, f"M{pos} 0V{SIDE}M0 {SIDE-pos}H{SIDE}", "#93a8bd", .7, stroke_opacity=.4)
        label(g, pos, SIDE+26, str(tick), 15, SUB, 500, "middle")
        label(g, -13, SIDE-pos+5, str(tick), 15, SUB, 500, "end")
    add(g, "rect", width=SIDE, height=SIDE, fill="none", stroke=LINE)
    label(g, -12, -15, "y (m)", 15, SUB, 500, "end")
    label(g, SIDE+22, SIDE+26, "x (m)", 15, SUB)

    def xy(r, prefix=""):
        return scale * float(r[prefix+"x"]), SIDE - scale * float(r[prefix+"y"])

    def line(row):
        points = (xy(row), xy(row, "end_"))
        return tuple(sorted((round(x, 3), round(y, 3)) for x, y in points))

    moves = [r for r in trace if r["action"] != "stop"]
    forward = {line(r) for r in moves if r["action"] == "forward" and not float(r["turn"])}
    reverse = {line(r) for r in moves if r["action"] == "reverse" and not float(r["turn"])}
    overlap = forward & reverse
    for row in moves:
        act = phase(row)
        color = COLORS[act]
        x, y = xy(row)
        u, v = xy(row, "end_")
        turn = float(row["turn"])
        yaw = float(row["yaw"])
        leg = add(g, "g", data_step=row["step"], data_action=row["action"], data_phase=act)
        if act == "pivot":
            # Display radius only. The vehicle centre is stationary.
            radius = 17
            u, v = x+radius*math.cos(yaw+turn), y-radius*math.sin(yaw+turn)
            x, y = x+radius*math.cos(yaw), y-radius*math.sin(yaw)
        else:
            # Separate the imposed approach and retreat along the same centreline.
            if line(row) in overlap and not turn:
                angle = math.atan2(y-v, u-x)
                leg.set("transform", f"translate({-4*math.sin(angle):.2f} {-4*math.cos(angle):.2f})")
            if turn:
                radius = abs(float(row["length"]) * scale / turn)
        cmd = f"A{radius:.4f} {radius:.4f} 0 {int(abs(turn)>math.pi)} {int(turn<0)}" if turn else "L"
        d = f"M{x:.2f} {y:.2f}{cmd} {u:.2f} {v:.2f}"
        path(leg, d, color, 4 if act == "pivot" else 5, stroke_linecap="round")
        if act != "pivot" and math.hypot(x-u, y-v) > 20:
            # Exact arc midpoint and displacement tangent, including reverse travel.
            dx, dy = u-x, v-y
            h = .5 * math.tan(turn/4)
            cx, cy = (x+u)/2 - dy*h, (y+v)/2 + dx*h
            angle = math.degrees(math.atan2(dy, dx))
            add(leg, "path", d="M6 0L-5 -5V5Z", fill=color, data_arrow="displacement",
                transform=f"translate({cx:.2f} {cy:.2f}) rotate({angle:.2f})")

    if overlap:
        first = next(r for r in moves if r["action"] == "reverse")
        x, y = xy(first)
        if first.get("wall_m", "na") != "na":
            distance = float(first["wall_m"])
            yaw = float(first["yaw"])
            u = x + scale*distance*math.cos(yaw)
            v = y - scale*distance*math.sin(yaw)
            path(g, f"M{x:.2f} {y:.2f}L{u:.2f} {v:.2f}", INK, 1.6, stroke_dasharray="4 3")
            path(g, f"M{x+16:.2f} {y:.2f}h37", COLORS["reverse"], 1.5)
            label(g, x+63, y-6, f'{float(first["time_s"]):g} s  开始倒车', 17, COLORS["reverse"], 700)
            label(g, x+63, y+19, f"前方墙格中心距 {distance:.1f} m", 15, SUB)
        for i, row in enumerate(moves[1:], 1):
            if row["action"] != "pivot" or moves[i-1]["action"] != "reverse":
                continue
            turns = takewhile(lambda r: r["action"] == "pivot", moves[i:])
            angle = sum(math.degrees(float(t["turn"])) for t in turns)
            x, y = xy(row)
            path(g, f"M{x-17:.2f} {y:.2f}h-75l-36 -36", ACTION["P"], 1.5)
            direction = "左" if angle > 0 else "右"
            label(g, x-124, y-49, f'原地{direction}转 {abs(angle):.0f}°', 17, ACTION["P"], 700, "end")
            break

    marks = [(xy(trace[0]), "S", INK), (xy(summary, "goal_"), "G", INK)]
    if summary["state"] != "reached":
        end = xy(trace[-1], "end_")
        # A pivot-only budget can leave the vehicle exactly at the start.
        if any(math.dist(end, pos) < 26 for pos, _, _ in marks):
            label(g, end[0]+23, end[1]+6, "止", 16, COLORS["reverse"], 700)
        else:
            marks.append((end, "止", COLORS["reverse"]))
    for (x, y), name, color in marks:
        add(g, "circle", cx=round(x, 2), cy=round(y, 2), r=12, stroke="white", stroke_width=2, fill=color)
        label(g, x, y+5, name, 14, "white", 700, "middle")
    return bool(overlap)


def timeline(svg, summary, trace, cell_count):
    label(svg, 796, 152, "动作时序", 22, INK, 700)
    label(svg, 1226, 152, f'{summary["steps"]} / {summary["budget"]} 步', 17, SUB, 500, "end")
    count = int(summary["steps"])
    unit = 240 / max(count, 1)
    for i, (act, title) in enumerate(zip(COLORS, ("强制前进", "倒车", "原地转向", "自主前进"))):
        y = 202 + 43*i
        color = COLORS[act]
        label(svg, 796, y, title, 16, color, 600)
        add(svg, "rect", x=886, y=y-13, width=240, height=14, fill="#edf2f6")
        length = 0
        for row in trace:
            if phase(row) == act:
                length += float(row["length"])
                add(svg, "rect", x=round(886+unit*int(row["step"]), 3), y=y-13,
                    width=round(unit, 3), height=14, fill=color)
        metric = f"{summary['pivots']} 次" if act == "pivot" else f"{length:.1f} m"
        label(svg, 1226, y, metric, 17, INK, 600, "end")
    for step in sorted({0, count//2, count}):
        label(svg, 886+unit*step, 361, str(step), 14, SUB, 500, "middle")
    path(svg, "M796 391H1226", LINE, 1)
    label(svg, 796, 436, "起止位姿", 22, INK, 700)
    for value, x in zip(("x (m)", "y (m)", "车头 (°)"), (1016, 1116, 1226)):
        label(svg, x, 436, value, 15, SUB, 500, "end")
    poses = [("S   起点", trace[0], ""), ("G   目标", summary, "goal_"), ("实际终点", trace[-1], "end_")]
    for i, (name, row, prefix) in enumerate(poses):
        y = 485 + i*40
        label(svg, 796, y, name, 17, SUB)
        for key, x in zip(("x", "y", "yaw"), (1016, 1116, 1226)):
            value = float(row[prefix+key])
            if key == "yaw":
                value = round(math.degrees(value), 1) % 360
            label(svg, x, y, f"{value:.1f}", 17, INK, 600, "end")
    path(svg, "M796 603H1226", LINE, 1)
    label(svg, 796, 648, "最终观测与逐步复核", 22, INK, 700)
    lines = [("快照版本", summary["version"]),
             ("已观测格", f"{cell_count:,}"),
             ("观测违规 / 真值违规", f'{summary["known_violations"]} / {summary["truth_violations"]}')]
    for i, (name, value) in enumerate(lines):
        label(svg, 796, 693+i*39, name, 17, SUB)
        label(svg, 1226, 693+i*39, value, 17, INK, 600, "end")


def plot(directory, summary):
    scene = summary["scene"]
    trace = read(directory, scene)
    cells = read(directory, scene+"_map")
    svg = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", width="1280", height="916",
                     viewBox="0 0 1280 916", **{"data-scene": scene,
                     "font-family": "Noto Sans CJK SC, Microsoft YaHei, sans-serif"})
    title = "有限观测下的闭环轨迹"
    add(svg, "title").text = title + " · " + SCENES[scene]
    add(svg, "rect", width=1280, height=916, fill="white")
    label(svg, 72, 57, title, 34, INK, 700)
    label(svg, 74, 94, f'T16   /   {scene}   {SCENES[scene]}   ·   观测半径 {float(summary["range_m"]):g} m'
          f'   ·   种子 {summary["seed"]}', 17, SUB)
    reached = summary["state"] == "reached"
    label(svg, 1226, 55, STATUS[summary["state"]], 25, ACTION["F" if reached else "R"], 700, "end")
    label(svg, 1226, 91, f'模拟时间 {float(trace[-1]["time_s"]):.1f} s', 17, SUB, 500, "end")
    offset = plot_map(svg, summary, trace, cells)
    timeline(svg, summary, trace, len(cells))
    for i, (kind, title) in enumerate(zip(TERRAIN, ("未知", "开阔地", "窄道", "坡面", "硬墙"))):
        x = 74 + i*130
        add(svg, "rect", x=x, y=862, width=24, height=18, fill=TERRAIN[kind], stroke=LINE)
        label(svg, x+35, 878, title, 16, SUB)
    note = "同线往返段并排显示，箭头表示位移方向。" if offset else "底图仅含最终观测，箭头表示位移方向。"
    label(svg, 1226, 878, note, 16, SUB, 400, "end")
    ET.indent(svg)
    ET.ElementTree(svg).write(directory / "episode.svg", encoding="utf-8", xml_declaration=True)


def default_binary():
    root = Path("build/offline")
    if sys.platform == "win32":
        for folder in (root, root / "Debug", root / "Release"):
            if (folder / "replay.exe").is_file():
                return folder / "replay.exe"
    return root / "replay"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, default=default_binary())
    parser.add_argument("--scene", choices=["all", *SCENES], default="all")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--output", type=Path, default=Path("build/replay"))
    args = parser.parse_args()
    if not 1 <= args.steps < 2**32 or not 0 <= args.seed < 2**32:
        parser.error("--steps must be positive and both integer options must fit uint32.")
    if not args.binary.is_file():
        parser.error(f"replay executable missing at {args.binary}. Build it or specify --binary.")
    args.output.mkdir(parents=True, exist_ok=True)
    scenes = list(T16_BATCH) if args.scene == "all" else [args.scene]
    summaries = {}
    columns = None
    for scene in scenes:
        command = [str(args.binary.resolve()), "--scene", scene, "--seed", str(args.seed),
                   "--steps", str(args.steps), "--output", str(args.output)]
        run = subprocess.run(command, stdout=subprocess.PIPE, encoding="utf-8", check=True)
        header, row = csv.reader(io.StringIO(run.stdout))
        if columns is None:
            columns = header
        if len(header) != len(row) or columns != header:
            raise ValueError(f"{scene}: inconsistent summary columns")
        summaries[scene] = dict(zip(header, row))
        if summaries[scene]["scene"] != scene:
            raise ValueError(f"{scene}: mismatched summary")
    plot(args.output, summaries["D" if args.scene == "all" else args.scene])
    data = io.StringIO()
    writer = csv.DictWriter(data, fieldnames=columns, lineterminator="\n")
    writer.writeheader()
    writer.writerows(summaries.values())
    content = data.getvalue().encode("utf-8")
    (args.output / "episodes.csv").write_bytes(content)
    sys.stdout.buffer.write(content)


if __name__ == "__main__":
    main()
